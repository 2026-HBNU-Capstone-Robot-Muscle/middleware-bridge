"""Run the unchanged source controller in one worker and one torque session."""
from datetime import datetime, timezone
import json
from pathlib import Path
from queue import Empty
import sys
import time

import numpy as np

from leap_hand_control.hardware_adapter import HandSample, TICK_RAD
from leap_hand_control.recorded_assets import RecordedAssets
from leap_hand_control.recorded_recovery import CommunicationRecovery, recovery_sampling


def motor_sample(state, acquired_at):
    from sequence_flip_checked import signed_current
    current = signed_current(state['current'])
    integers = lambda values: tuple(int(v) for v in values)
    return HandSample(acquired_at, integers(state['position']), integers(state['goal']),
                      tuple(float(v) for v in current), tuple(float(v)/10 for v in state['voltage']),
                      integers(state['temperature']), integers(state['torque']), integers(state['error']))


def full_sync_snapshot(bus, fields):
    """Read one full telemetry block per motor using a single Sync READ."""
    ids = list(range(1, 17))
    values = {name: np.empty(16, dtype=np.int64) for name, _, _ in fields}
    deadline = time.monotonic() + .2
    bus.cancel_callback()
    try:
        comm = bus.packet.syncReadTx(bus.port, 64, 83, ids, len(ids), False)
        if comm:
            raise RuntimeError(f'Sync READ transmit failed: comm={comm}')
        for motor in ids:
            bus.cancel_callback()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('Complete Sync READ exceeded shared200ms')
            bus.port.setPacketTimeoutMillis(min(.040, remaining) * 1000)
            data, comm, error = bus.packet.readRx(bus.port, motor, 83)
            if error:
                raise RuntimeError(f'ID{motor} Sync READ device error={error}')
            if comm in (-3001, -3002):
                raise TimeoutError(f'ID{motor} Sync READ comm={comm}')
            if comm or len(data) != 83:
                raise RuntimeError(f'ID{motor} incomplete Sync READ: comm={comm}, bytes={len(data)}')
            for name, address, size in fields:
                offset = address - 64
                values[name][motor-1] = int.from_bytes(data[offset:offset+size], 'little')
        if time.monotonic() >= deadline:
            raise TimeoutError('Complete Sync READ exceeded shared200ms')
        return values
    finally:
        bus.port.is_using = False


def verify_sync_off(bus, fields, report):
    """Require a fresh addressed status packet with torque=0 from every motor."""
    began = time.monotonic()
    event = dict(method='sync_read_full16', full16_required=True, budget_ms=200,
                 motion_retry_allowance_used=False)
    report.setdefault('independent_shutdown_checks', []).append(event)
    try:
        state = full_sync_snapshot(bus, fields)
        unknown = [i + 1 for i, (torque, error) in enumerate(zip(state['torque'], state['error']))
                   if torque != 0 or error != 0]
        event['torque'] = state['torque'].tolist()
        event['hardware_errors'] = state['error'].tolist()
    except (RuntimeError, OSError) as exc:
        unknown = list(range(1, 17))
        event['error'] = str(exc)
    event.update(verified=not unknown, unconfirmed_ids=unknown,
                 elapsed_ms=1000 * (time.monotonic() - began))
    return unknown


class CommandSequence:
    """Append exact source trajectories only after a checked G boundary.

    The original run_pose loop owns configuration, guards, every write and
    cleanup. Its rows are a mutable list; extending it does not restart the loop.
    """

    def __init__(self, assets, pose, plan, first, requests, report, completed):
        self.assets, self.pose, self.plan = assets, pose, plan
        self.first, self.requests = first, requests
        self.report, self.completed = report, completed
        self.reference = plan.TwoAxisCycle()
        self.speed = assets.speed_controller()
        self.bus = None
        self.rows_list, self.labels, self.legs = [], [], []
        self.original_rows, self.indices, self.row_limits = [], [], []
        self.actual_rows = self.rows_list
        self.index, self.moving = 0, False
        self.active = None
        self.active_leg = 'entry'
        self.confirmed = 0
        self.previous_state = None

    def current_bounds(self):
        return (self.reference.horizontal_bounds() if self.active_leg == 'horizontal'
                else self.plan.ORIGINAL_BOUNDS())

    def runtime_limits(self):
        from contextlib import contextmanager
        @contextmanager
        def scoped():
            if self.pose.bounds is not self.plan.ORIGINAL_BOUNDS:
                raise RuntimeError('Unexpected recorded bounds override.')
            old = self.pose.bounds
            self.pose.bounds = self.current_bounds
            try:
                with self.speed.VerticalSpeedTrial.runtime_scope(self):
                    yield
            finally:
                self.pose.bounds = old
        return scoped()

    def _constant(self, label):
        self.indices.append(len(self.original_rows))
        self.original_rows.append(self.assets.grip.copy())
        self.rows_list.append(self.assets.grip.copy())
        self.labels.append(label)
        self.legs.append('entry')
        self.row_limits.append(2)

    def _limit(self):
        return int(self.row_limits[self.index]) if self.moving else 2

    def validate_packet(self, value, previous, entry):
        # The same exact-next-packet and dense2tick proof used by the checked
        # standalone speed trials. Arbitrary6tick targets are not admitted.
        return self.speed.VerticalSpeedTrial.validate_packet(self, value, previous, entry)

    def _append(self, job):
        token, payload = job[:2]
        history = self.report.setdefault('requested_commands', [])
        if not any(row['token'] == token for row in history):
            history.append(dict(token=token, **(job[2] if len(job) > 2 else {})))
        kinds = (payload,) if isinstance(payload, str) else tuple(payload)
        kinds = kinds or ('grip',)
        for leg, kind in enumerate(kinds):
            if leg:
                # At least three fresh guarded G samples between route legs.
                for _ in range(4):
                    self._constant(f'ros_{token}_join_G_{leg}')
            goals = self.assets.goals[kind]
            dense = self.assets.dense_goals[kind]
            bounds = self.reference.horizontal_bounds if kind=='horizontal' else self.plan.ORIGINAL_BOUNDS
            if len(dense):
                self.reference.check_rows(self.assets.grip,dense,bounds)
            offset = len(self.original_rows)
            self.original_rows.extend(q.copy() for q in dense)
            self.indices.extend(int(i)+offset for i in self.assets.source_indices[kind])
            self.row_limits.extend(int(i) for i in self.assets.step_limits[kind])
            prefix = f'ros_{token}_' if len(kinds) == 1 else f'ros_{token}_leg_{leg}_'
            self.rows_list.extend(q.copy() for q in goals)
            self.labels.extend(prefix+str(p) for p in self.assets.phases[kind])
            self.legs.extend([kind]*len(goals))
            self._constant(prefix+'final_G_check')
        self.active = job
        self.confirmed, self.previous_state = 0, None
        self.report['planned_goals'] = len(self.rows_list)
        self.report['holding'] = False

    def rows(self, current):
        self.active_leg = 'entry'
        # Reuse the source entry and its checked original joint bounds.
        from build_vertical_direct_grip_20261118 import grip_entry
        intro, labels = grip_entry(current, self.assets.grip)
        self.reference.check_rows(current, intro, self.plan.ORIGINAL_BOUNDS)
        self.rows_list = [q.copy() for q in intro]+[self.assets.grip.copy() for _ in range(40)]
        self.actual_rows = self.rows_list
        self.original_rows = [q.copy() for q in self.rows_list]
        self.indices = list(range(len(self.rows_list)))
        self.row_limits = [2]*len(self.rows_list)
        self.entry = np.asarray(current).copy()
        self.index, self.moving = 0, False
        self.labels = ['ros_entry_'+p for p in labels]+['ros_entry_settle_G']*40
        self.legs = ['entry']*len(self.rows_list)
        self._append(self.first)
        return self.rows_list

    def metadata(self):
        return dict(workflow='middleware_recorded_G_command_G',
                    source_candidate_sha256=self.assets.manifest['candidate_sha256'],
                    automatic_stage_transitions_enabled=True, phase_gate_indices={},
                    intermediate_OFF_included=False, period_seconds=.075,
                    maximum_step_ticks=6, entry_maximum_step_ticks=2,
                    original_dense_source_maximum_step_ticks=2,
                    speed_scope='exact_next_selected_source_target_only', current_cap_ma=450,
                    physical_cube_orientation_verified=False,
                    completion_basis='joint_path_and_three_checked_G_samples')

    def _confirm_previous_hold(self):
        if self.active is None or self.bus is None:
            return
        phase = f'ros_{self.active[0]}_G_hold'
        state = getattr(self.bus, 'last_reviewed_state', None)
        if self.report.get('phase') != phase or state is None or state is self.previous_state:
            return
        self.previous_state = state
        valid = (np.array_equal(state['goal'], self.assets.grip)
                 and np.all(state['torque'] == 1)
                 and np.max(abs(state['position']-self.assets.grip))*TICK_RAD <= .12)
        if not valid:
            self.confirmed = 0
            return
        self.confirmed += 1
        if self.confirmed == 3:
            self.completed(self.active[0])
            self.report.setdefault('completed_commands', []).append(dict(
                token=self.active[0], kind=self.active[1], checked_G_samples=3))
            self.active = None

    def phase(self, index, moving):
        self.index, self.moving = index, moving
        if moving:
            self.active_leg = self.legs[index]
            return self.labels[index]
        self.active_leg = 'entry'
        self._confirm_previous_hold()
        if self.active is None:
            try:
                job = self.requests.get_nowait()
            except Empty:
                return 'ros_G_hold'
            self._append(job)
            # This iteration still samples G. New goals start on the next one.
            return 'ros_next_command_G_boundary'
        return f'ros_{self.active[0]}_G_hold'

    @staticmethod
    def period(index, moving):
        return .075

    @staticmethod
    def ready(index):
        return True

    @staticmethod
    def message(phase):
        return phase


class SourceRuntime:
    """Only run() accesses serial; construction/asset checks never open a device."""

    def __init__(self, source_root, *, expected_port='', results_dir=None):
        self.assets = RecordedAssets(source_root)
        self.expected_port = expected_port
        self.results_dir = Path(results_dir) if results_dir else None
        self.shutdown_confirmed = False
        self.all_torque_off_verified = False
        self.settings_restored = False
        self.communication = CommunicationRecovery()

    def communication_status(self, now):
        return self.communication.status(now)

    def run(self, stop, requests, sample, completed, ready):
        pose, plan = self.assets.import_controller()
        recovery = self.assets.recovery_controller()
        from final_grip_single_instance_20261116 import SingleInstance
        report = dict(status='starting', holding=False, all_torque_off_verified=False,
                      settings_restored=False, source_commit=self.assets.summary()['source_commit'])
        bus, folder = None, None
        if self.results_dir is not None:
            stamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
            folder = self.results_dir / ('recorded_motion_'+stamp)
            folder.mkdir(parents=True, exist_ok=False)

        def cancel():
            if stop.is_set():
                raise pose.OperatorStop()

        tracker = self.communication

        class ObservedBus(recovery.PauseBus):
            _last_full_read = None

            def _motion_operation(self):
                began = time.monotonic()
                admitted = ('accepted_start_goal' in report and not self._shutdown_started)
                if admitted:
                    tracker.reading(began)
                try:
                    result = super()._motion_operation()
                    state, comm, error, _ = result
                    if admitted and comm in (-3001, -3002) and not error:
                        tracker.missing(began)
                    if not comm and not error:
                        self._last_full_read = state, began
                    return result
                finally:
                    if admitted:
                        tracker.read_finished()

            def off(self):
                # run_pose calls off() from finally, before its exception reaches run().
                # Expose that first failure while the worker independently verifies OFF.
                cause = sys.exc_info()[1]
                if isinstance(cause, Exception) and not isinstance(cause, pose.OperatorStop):
                    tracker.failed(cause)
                return super().off()

            def _verify_OFF(self):
                if report.get('independent_shutdown_checks'):
                    # After individual OFF writes, retain the independent unicast check.
                    return super()._verify_OFF()
                return verify_sync_off(self, pose.FIELDS, report)

            def snapshot(self, *, idle_poll=False):
                began = time.monotonic()
                # Initial/Sync READs call the source snapshot path directly.
                idle_read = 'accepted_start_goal' not in report
                if idle_read:
                    tracker.reading(began)
                try:
                    shutdown = getattr(self, '_shutdown_started', False)
                    preload = report.get('off_preload_confirmation', {}).get('accepted') is False
                    if shutdown and getattr(self, '_off_verified', False):
                        restored = full_sync_snapshot(self, pose.FIELDS)
                        if np.any(restored['torque']) or np.any(restored['error']):
                            report['all_torque_off_verified'] = self._off_verified = False
                            raise RuntimeError('OFF restoration readback has torque ON or a motor error.')
                        return restored
                    if idle_poll or (preload and not shutdown and 'phase' not in report):
                        state = full_sync_snapshot(self, pose.FIELDS)
                    else:
                        state = super().snapshot()
                    latest = self._last_full_read
                    acquired = latest[1] if latest is not None and latest[0] is state else began
                    self._last_full_read = state, acquired
                    sample(motor_sample(state, acquired))
                    return state
                except (RuntimeError, TimeoutError) as exc:
                    deadline_errors = (
                        'Complete Sync READ exceeded shared200ms',
                        'Shared200ms expired before Sync READ',
                        'Shared200ms expired after Sync READ transmit',
                    )
                    idle_timeout = idle_poll and isinstance(exc, TimeoutError)
                    if (self.controlled or (not idle_timeout and str(exc) not in deadline_errors)
                            or getattr(self, '_idle_retry_active', False)):
                        raise
                    stamp = time.perf_counter()
                    recent = [at for at in self._read_recovery_times if stamp - at < 10.]
                    if len(recent) >= 3:
                        raise
                    self._read_recovery_times = [*recent, stamp]
                    was_pending = tracker.status(began)['active']
                    tracker.missing(began)
                    report.setdefault('idle_read_retries', []).append(str(exc))
                    # Both reads must complete under the original per-read limit.
                    self._idle_retry_active = True
                    try:
                        if idle_timeout:
                            from combined_quiet_reserve_20261029 import quiet
                            quiet(self, time.perf_counter() + .2, {})
                        first = self.snapshot()
                        motor_sample(first, self._last_full_read[1]).validate()
                        state = self.snapshot()
                        motor_sample(state, self._last_full_read[1]).validate()
                    finally:
                        self._idle_retry_active = False
                    if not was_pending:
                        tracker.validated()
                    return state
                finally:
                    if idle_read:
                        tracker.read_finished()

        def validated(bus, state):
            latest = bus._last_full_read
            if latest is None or latest[0] is not state:
                raise RuntimeError('No acquisition timestamp for recovered full motor state.')
            # Pause probes bypass snapshot(); publish their newly measured
            # final state with the actual acquisition time, never "now".
            sample(motor_sample(state, latest[1]))

        failure = None
        try:
            with SingleInstance(self.assets.root / '.final_grip_pose.lock'):
                bus = ObservedBus(report, cancel)
                if self.expected_port and report['port'].casefold() != self.expected_port.casefold():
                    raise RuntimeError('Detected source USB port differs from explicitly selected port; no writes.')
                pose.preflight(bus, report, self.assets.grip)  # Read only.
                ready(tuple(int(x) for x in self.assets.grip))
                while not stop.is_set():
                    try:
                        first = requests.get(timeout=.025)
                        break
                    except Empty:
                        bus.snapshot(idle_poll=True)
                else:
                    return
                cancel()
                # The request-time preflight is read-only and may outlast a snapshot.
                tracker.missing(time.monotonic())
                request_preflight_deadline = tracker.status(time.monotonic())['deadline']
                initial, start, _ = pose.preflight(bus, report, self.assets.grip)
                sequence = CommandSequence(self.assets, pose, plan, first, requests, report, completed)
                sequence.bus = bus
                rows = sequence.rows(start)
                cancel()
                if (request_preflight_deadline is not None
                        and time.monotonic() >= request_preflight_deadline):
                    raise RuntimeError('Recorded request preflight exceeded its READ deadline.')
                with sequence.runtime_limits(), recovery_sampling(recovery, tracker, validated):
                    pose.run_pose(bus, initial, start, rows, report, cancel,
                                  sequence=sequence, limit=float('inf'))
        except pose.OperatorStop:
            report['status'] = 'stopped_by_request'
        except BaseException as exc:
            failure = exc
            report.update(status='fault', error=str(exc))
        finally:
            tracker.finish()
            if bus is not None:
                bus.close()
            self.shutdown_confirmed = (bus is None or not bus.controlled or bool(
                report['all_torque_off_verified'] and report['settings_restored']))
            self.all_torque_off_verified = bool(report['all_torque_off_verified'])
            self.settings_restored = bool(report['settings_restored'])
            report['serial_port_closed'] = True
            if folder is not None:
                (folder/'result.json').write_text(
                    json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        if report.get('cleanup_error'):
            detail = f'{failure}; ' if failure is not None else ''
            raise RuntimeError(detail + 'STOP_UNCONFIRMED: ' + report['cleanup_error']) from failure
        if bus is not None and bus.controlled and not (
                report['all_torque_off_verified'] and report['settings_restored']):
            raise RuntimeError('STOP_UNCONFIRMED: OFF/restoration not verified.') from failure
        if failure is not None:
            raise failure
