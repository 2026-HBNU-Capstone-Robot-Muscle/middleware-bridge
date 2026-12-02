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


def full_sync_snapshot(bus, fields, *, budget_s=.2, first_id=1, trace=None):
    """Read one full telemetry block per motor using a single Sync READ."""
    ids = list(range(1, 17))
    if first_id not in ids:
        raise ValueError('Invalid first motor ID')
    ids = ids[first_id-1:] + ids[:first_id-1]
    if trace is not None:
        trace.update(first_id=first_id, completed_ids=[])
    values = {name: np.empty(16, dtype=np.int64) for name, _, _ in fields}
    deadline = time.monotonic() + min(.2, budget_s)
    bus.cancel_callback()
    try:
        if time.monotonic() >= deadline:
            raise TimeoutError('Complete Sync READ exceeded shared200ms')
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
            if trace is not None:
                trace['completed_ids'].append(motor)
        if time.monotonic() >= deadline:
            raise TimeoutError('Complete Sync READ exceeded shared200ms')
        return values
    finally:
        bus.port.is_using = False


def reopen_silent_adapter(bus, event, list_ports):
    """Renew only the host handle after sustained no-reply attempts during a motion pause."""
    if ('host_reopen' in event or not bus._motion_paused or bus._shutdown_started
            or bus.read_only or not bus.controlled or bus.port.is_using):
        return
    # The last row is the current, still unissued read.
    recent = event['attempts'][-13:-1]
    if len(recent) != 12:
        return
    for attempt in recent:
        d = attempt.get('details', {})
        first_missing = (d.get('reason') == 'ID1 Sync READ comm=-3001'
                         or (d.get('first_incomplete_id') == 1 and not d.get('completed_ids')
                             and d.get('received_data_bytes') == 0))
        if (attempt.get('communication') != -3001 or attempt.get('device_error') != 0
                or attempt.get('quiet', {}).get('discarded_bytes') != 0 or not first_missing):
            return
    serial = bus.port.ser
    def matches_original():
        matches = [p.device for p in list_ports() if (p.vid, p.pid, p.serial_number)
                   == (0x0403, 0x6014, 'FTBENPSAA')]
        return matches == [bus.report['port']] and serial.port == matches[0]

    trace = event['host_reopen'] = dict(after_attempt=recent[-1]['attempt'], status='checking')
    if not matches_original() or serial.baudrate != 1000000 or not serial.is_open:
        trace['status'] = 'skipped_identity_or_port_changed'
        return
    bus.cancel_callback()
    try:
        serial.close()
        serial.open()  # Same pyserial instance, settings, SDK transport and packet guards.
        if not matches_original():
            serial.close()
            raise RuntimeError('USB adapter identity changed during host reopen')
        observer = getattr(bus, '_driver_error_observer', None)
        if observer is not None:
            from serial_error_observer_20261125 import handle_value
            observer.handle = handle_value(serial._port_handle)
        trace['status'] = 'opened_awaiting_full_health'
    except Exception as exc:
        trace.update(status='failed', error=str(exc))
        raise
    bus.cancel_callback()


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
        settle_count = 41 if self.assets.fast_grip_trial else 40
        dense = [q.copy() for q in intro]+[self.assets.grip.copy() for _ in range(settle_count)]
        labels = [*labels, *['direct_entry_settle']*settle_count]
        if self.assets.fast_grip_trial:
            from leap_keyboard_rotate_grip_fast_entry_3x_20261201 import (
                FAST_ENTRY_PHASES, select_initial_grip_rows)
            chosen, labels, indices = select_initial_grip_rows(current, dense, labels)
            self.row_limits = [6 if phase in FAST_ENTRY_PHASES else 2 for phase in labels]
            self.rows_list = list(chosen)
            self.indices = indices.tolist()
        else:
            self.rows_list = dense.copy()
            self.indices = list(range(len(dense)))
            self.row_limits = [2]*len(dense)
        self.actual_rows = self.rows_list
        self.original_rows = dense
        self.entry = np.asarray(current).copy()
        self.index, self.moving = 0, False
        self.labels = [('ros_entry_settle_G' if p == 'direct_entry_settle' else 'ros_entry_'+p)
                       for p in labels]
        self.legs = ['entry']*len(self.rows_list)
        self._append(self.first)
        return self.rows_list

    def metadata(self):
        return dict(workflow='middleware_recorded_G_command_G',
                    source_candidate_sha256=self.assets.manifest['candidate_sha256'],
                    automatic_stage_transitions_enabled=True, phase_gate_indices={},
                    intermediate_OFF_included=False, period_seconds=.075,
                    tracking_pacing_thresholds_ticks=[40, 56],
                    tracking_pacing_periods_seconds=[.1125, .150],
                    fast_grip_trial=self.assets.fast_grip_trial,
                    maximum_step_ticks=20 if self.assets.fast_grip_trial else 6,
                    entry_maximum_step_ticks=6 if self.assets.fast_grip_trial else 2,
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

    def reset_hold_confirmation(self):
        self.confirmed, self.previous_state = 0, None

    def period(self, index, moving):
        state = getattr(self.bus, 'last_reviewed_state', None)
        if not moving or state is None:
            return .075
        predicted = int(np.max(abs(self.rows_list[index] - state['position'])))
        delay = .150 if predicted >= 56 else (.1125 if predicted >= 40 else .075)
        if delay > .075:
            log = self.report.setdefault('tracking_pacing', dict(slowed_cycles=0, worst_predicted_ticks=0))
            log['slowed_cycles'] += 1
            log['worst_predicted_ticks'] = max(log['worst_predicted_ticks'], predicted)
        return delay

    @staticmethod
    def ready(index):
        return True

    @staticmethod
    def message(phase):
        return phase


class SourceRuntime:
    """Only run() accesses serial; construction/asset checks never open a device."""

    def __init__(self, source_root, *, expected_port='', results_dir=None, fast_grip_trial=False):
        self.assets = RecordedAssets(source_root, fast_grip_trial=fast_grip_trial)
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
        partial = self.assets.partial_recovery_controller()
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

        class ObservedBus(partial.RecoveryBus):
            _last_full_read = None

            def _motion_operation(self):
                began = time.monotonic()
                admitted = ('accepted_start_goal' in report and not self._shutdown_started)
                first_read = getattr(self, '_first_guarded_read', False)
                self._first_guarded_read = False
                try:
                    result = super()._motion_operation()
                except RuntimeError as exc:
                    transport_deadlines = (
                        'Complete Sync READ exceeded shared200ms',
                        'Shared200ms expired before Sync READ',
                        'Shared200ms expired after Sync READ transmit',
                    )
                    if (not admitted or not (first_read or self._motion_paused)
                            or str(exc) not in transport_deadlines):
                        raise
                    tracker.missing(began)
                    if self._motion_paused:
                        return None, -3001, 0, dict(reason=str(exc))
                    raise recovery.LinkReadFailure(str(exc)) from exc
                state, comm, error, _ = result
                if admitted and comm in (-3001, -3002) and not error:
                    tracker.missing(began)
                if not comm and not error:
                    self._last_full_read = state, began
                return result

            def pause_probe(self, method, deadline):
                # Two full Sync READs fit in the same 200ms confirmation window.
                # Alternate pairs with the original paired/unicast probes.
                from serial.tools.list_ports import comports
                event = report['communication_pause_events'][-1]
                reopen_silent_adapter(self, event, comports)
                if time.perf_counter() >= deadline:
                    return None, -3001, 0, dict(reason='Pause probe time expired')
                attempt = event['attempts'][-1]
                self.resumed_on_sync = (attempt['attempt'] - 1) % 4 < 2
                if not self.resumed_on_sync:
                    return super().pause_probe(method, deadline)
                attempt['method'] = 'full16_sync'
                began = time.monotonic()
                first_id = 1
                if event.get('host_reopen', {}).get('status') == 'opened_awaiting_full_health':
                    # Start on a different finger on successive full reads so one
                    # missing responder cannot hide every other reply in the log.
                    reads = event.get('sync_reads_after_reopen', 0)
                    first_id = 1 + (8 + 5 * reads) % 16
                    event['sync_reads_after_reopen'] = reads + 1
                trace = dict(read_method='full16_sync')
                try:
                    state = full_sync_snapshot(self, pose.FIELDS,
                                               budget_s=deadline-time.perf_counter(),
                                               first_id=first_id, trace=trace)
                except TimeoutError as exc:
                    return None, -3001, 0, dict(trace, reason=str(exc))
                self._last_full_read = state, began
                self._notice_partial(state)
                return state, 0, 0, trace

            def recovery_read(self, deadline):
                state = super().recovery_read(deadline)
                self._last_full_read = state, self._last_full_read[1]
                return state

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

            def _recover_idle_read(self, cause):
                from combined_quiet_reserve_20261029 import quiet

                method = 'sync'
                while True:
                    self.cancel_callback()
                    stamp = time.perf_counter()
                    recent = [at for at in self._read_recovery_times if stamp - at < 10.]
                    if len(recent) >= 3:
                        raise RuntimeError(
                            f'Idle READ recovery exhausted (3 retries/10s): {cause}') from cause
                    self._read_recovery_times = [*recent, stamp]
                    report.setdefault('idle_read_retries', []).append(str(cause))
                    attempts = report.setdefault('idle_read_fallback_attempts', [])
                    attempts.append(dict(method=method, cause=str(cause)))

                    try:
                        quiet(self, stamp + .2, {})
                    except RuntimeError as exc:
                        if str(exc) != 'Shared200ms expired during READ resynchronization; no target advance':
                            raise
                        cause = exc
                        continue

                    try:
                        for _ in range(2):
                            acquired = time.monotonic()
                            if method == 'sync':
                                state = full_sync_snapshot(self, pose.FIELDS)
                            else:
                                state, comm, error, _ = self._unicast_full_health()
                                if error or comm not in (0, -3001, -3002):
                                    raise RuntimeError(f'Full16 READ device/transport error: {comm}, {error}')
                                if comm or state is None:
                                    raise TimeoutError('Full16 unicast READ incomplete')
                            motor_sample(state, acquired).validate()
                    except TimeoutError as exc:
                        # Start the pair again after a partial or late read.
                        cause = exc
                        method = 'unicast'
                        continue
                    attempts[-1]['validated_pair'] = True
                    return state, acquired

            def snapshot(self, *, idle_poll=False):
                began = time.monotonic()
                # The startup and idle paths read directly, outside the motion sampler.
                idle_read = 'accepted_start_goal' not in report
                failures_before = len(report.get('read_failures', ()))
                recovered_idle = False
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
                    if idle_poll:
                        try:
                            state = full_sync_snapshot(self, pose.FIELDS)
                        except TimeoutError as exc:
                            tracker.missing(began)
                            state, began = self._recover_idle_read(exc)
                            recovered_idle = True
                    elif preload and not shutdown and 'phase' not in report:
                        state = full_sync_snapshot(self, pose.FIELDS)
                    else:
                        state = super().snapshot()
                    latest = self._last_full_read
                    acquired = latest[1] if latest is not None and latest[0] is state else began
                    self._last_full_read = state, acquired
                    sample(motor_sample(state, acquired))
                    if recovered_idle:
                        tracker.validated()
                    return state
                except (RuntimeError, TimeoutError) as exc:
                    deadline_errors = (
                        'Complete Sync READ exceeded shared200ms',
                        'Shared200ms expired before Sync READ',
                        'Shared200ms expired after Sync READ transmit',
                        'Shared200ms expired during READ resynchronization; no target advance',
                        'Full16 health read not confirmed within200ms; no target advance',
                    )
                    failed_reads = report.get('read_failures', [])[failures_before:]
                    transient_read = (str(exc) == 'Repeated/error health read; no target advance'
                                      and bool(failed_reads) and all(
                                          x.get('communication') in (-3001, -3002)
                                          and x.get('device_error') == 0 for x in failed_reads))
                    if (idle_poll or shutdown or self.controlled
                            or not (isinstance(exc, TimeoutError)
                                    or str(exc) in deadline_errors or transient_read)):
                        raise
                    was_pending = tracker.status(began)['active']
                    tracker.missing(began)
                    state, acquired = self._recover_idle_read(exc)
                    self._last_full_read = state, acquired
                    sample(motor_sample(state, acquired))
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
            with SingleInstance(self.assets.lock_root / '.final_grip_pose.lock'):
                bus = ObservedBus(report, cancel)
                report.setdefault('communication_pause_policy', {})['port_reopen'] = (
                    'once_after_12_consecutive_no_reply_attempts_same_USB')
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
                with sequence.runtime_limits(), recovery_sampling(recovery, tracker, validated,
                        partial=partial, reset_hold=sequence.reset_hold_confirmation):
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
