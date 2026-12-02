"""A/B rotation trial with bounded recovery of a partially interrupted hand."""
from contextlib import contextmanager
import math
import time

import numpy as np

from goal_aware_progress_guard_20261025 import GoalAwareProgress
import grip_pause_resume_10s_trial_20261125 as pause
import leap_keyboard_rotate_grip_20261125 as keyboard
import leap_measured_grip_hold_20261117 as pose
import sequence_flip_checked as checked
from speed_trial_state_observer_20261125 import ObservedPauseBus
from vertical_speed_trial_plan_20261125 import ORIGINAL_VALIDATOR

MAX_EXPIRED_LAG_TICKS = 20
RECOVERY_SECONDS = 6.0
RETURN_PERIOD = .075
OFF_SETTLE_S = .5
ENABLE_GOAL_READBACK_TICKS = 10
MOTION_RATE_SAMPLES = 8
MAX_RECOVERY_STEP = 20
RAM_FIELDS = {name: (address, size) for name, address, size in pose.FIELDS}
WRITE_FIELDS = {'watchdog', 'current_cap', 'acceleration', 'velocity', 'goal', 'torque'}


class PartialState(RuntimeError):
    pass


class RecoveryBus(ObservedPauseBus):
    def _notice_partial(self, state):
        if (state is not None and self.controlled and not self.read_only
                and not self._shutdown_started and 'accepted_start_goal' in self.report
                and getattr(self, '_detect_partial', False)
                and (np.any(state['torque'] != 1) or np.any(state['watchdog'] != 25))):
            raise PartialState('Complete read reports torque loss or watchdog change')

    def snapshot(self):
        state = super().snapshot()
        self._notice_partial(state)
        return state

    def pause_probe(self, method, deadline):
        state, comm, error, details = super().pause_probe(method, deadline)
        if not comm and not error and time.perf_counter() < deadline:
            self._notice_partial(state)
        return state, comm, error, details

    def recovery_read(self, deadline):
        self.cancel_callback()
        end = min(deadline, time.perf_counter() + .2)
        method = 'full16_unicast' if self._using_unicast else 'paired_sync'
        state, comm, error, _ = super().pause_probe(method, end)
        if comm or error or state is None or time.perf_counter() >= end:
            raise RuntimeError(f'Recovery full16 READ failed: comm={comm}, error={error}')
        return {key: pose.vector(state[key]) for key in RAM_FIELDS}

    def verify_reset_config(self, indices, start, command, deadline):
        end = min(deadline, time.perf_counter() + .2)
        for index in indices:
            motor = int(index) + 1
            data, comm, error = self._read_motor(motor, 0, 56, end)
            if comm or error or len(data) != 56:
                raise RuntimeError(f'ID{motor} recovery configuration READ failed')

            def value(address, size=1):
                return int.from_bytes(bytes(data[address:address+size]), 'little')

            if (value(0, 2) != 1240 or value(6) < 38 or value(7) != motor
                    or value(8) != 3 or value(10) != 0 or value(11) != 5
                    or value(20, 4) != 0 or value(38, 2) < 450
                    or min(start[index], command[index]) < value(52, 4)
                    or max(start[index], command[index]) > value(48, 4)):
                raise RuntimeError(f'ID{motor} recovery configuration mismatch')

    def recovery_write(self, field, indices, values, deadline):
        self.cancel_callback()
        if (self.read_only or self._shutdown_started or self._motion_paused
                or not getattr(self, '_in_partial_recovery', False)
                or time.perf_counter() >= deadline):
            raise RuntimeError('Recovery write is unavailable')
        if field not in WRITE_FIELDS:
            raise RuntimeError('Register outside the recovery write scope')
        if not len(indices):
            return
        address, size = RAM_FIELDS[field]
        writer = self.sdk.GroupSyncWrite(self.port, self.packet, address, size)
        try:
            for index, value in zip(indices, values, strict=True):
                if not writer.addParam(int(index)+1, list(int(value).to_bytes(size, 'little'))):
                    raise RuntimeError(f'Could not assemble recovery {field} packet')
            if writer.txPacket() != self.sdk.COMM_SUCCESS:
                raise RuntimeError(f'Recovery {field} write failed')
        finally:
            writer.clearParam()
        self.report['partial_torque_recovery']['writes'].append(dict(
            field=field, ids=(np.asarray(indices)+1).tolist(), values=list(map(int, values))))


def recent_motion_pace(report):
    """Use the recent peak joint step per elapsed normal motion cycle."""
    history = report.get('samples', [])[-128:]
    intervals = []
    for older, newer in zip(reversed(history[:-1]), reversed(history[1:])):
        if (older['phase'] != newer['phase'] or older.get('sample_role')
                or newer.get('sample_role')):
            continue
        elapsed = newer['t'] - older['t']
        step = int(np.max(abs(pose.encoder_vector(newer['goal'])
                              - pose.encoder_vector(older['goal']))))
        if 0 < elapsed <= .25 and 0 < step <= MAX_RECOVERY_STEP:
            intervals.append((step, max(elapsed, RETURN_PERIOD)))
            if len(intervals) == MOTION_RATE_SAMPLES:
                break
    if not intervals:
        return 2, RETURN_PERIOD, 0
    rate = sum(step for step, _ in intervals) / sum(elapsed for _, elapsed in intervals)
    step = min(MAX_RECOVERY_STEP, max(1, math.ceil(rate * RETURN_PERIOD)))
    return step, max(RETURN_PERIOD, step / rate), len(intervals)


def restore(bus, command, report, phase, *, snapshot_check=None, extend_deadline=None,
            now=time.perf_counter, sleep=time.sleep):
    completed = report.get('completed_goals', 0)
    previous_event = report.get('partial_torque_recovery')
    if previous_event and (previous_event['status'] != 'resumed'
                           or completed <= previous_event['completed_goals_after']):
        raise RuntimeError('Partial torque or watchdog fault repeated without motion progress')
    if (not bus.controlled or bus.read_only or bus._shutdown_started or bus._motion_paused
            or 'accepted_start_goal' not in report
            or not np.array_equal(command, bus.last_goal_command)):
        raise RuntimeError('No active checked target to recover')
    prior = pose.encoder_vector(bus.last_reviewed_state['position'])
    command = pose.encoder_vector(command)
    began = now()
    deadline = began + RECOVERY_SECONDS
    if previous_event:
        report.setdefault('partial_torque_recovery_history', []).append(previous_event)
    event = report['partial_torque_recovery'] = dict(status='checking', phase=phase,
        held_command=command.tolist(), completed_goals_before=completed, writes=[])
    bus._in_partial_recovery = True

    def read():
        bus.cancel_callback()
        if now() >= deadline:
            raise RuntimeError('Partial recovery exceeded its planned deadline')
        return bus.recovery_read(deadline)

    def write(field, indices, value):
        values = np.broadcast_to(value, (len(indices),))
        bus.recovery_write(field, indices, values, deadline)

    def verify(state, torque, watchdog, goals, *, allow_unconfigured_off=False):
        mismatch = {}
        for name, expected in (('torque', torque), ('watchdog', watchdog), ('goal', goals)):
            changed = state[name] != expected
            if name == 'goal':
                changed &= torque == 1
            if np.any(changed):
                mismatch[name] = [
                    dict(id=int(i)+1, expected=int(expected[i]), actual=int(state[name][i]))
                    for i in np.flatnonzero(changed)]
        if mismatch:
            event['readback_mismatch'] = mismatch
            fields = '/'.join(mismatch)
            raise RuntimeError(f'{fields} readback changed during partial recovery')
        actual = pose.encoder_vector(state['position'])
        # Run normal health checks for all joints. Only the expected fields of
        # still-OFF joints may differ before their RAM settings and goal are set.
        assumed = dict(state, torque=np.ones(16, dtype=int), watchdog=np.full(16, 25),
                       goal=state['goal'].copy())
        expected = goals.copy()
        if allow_unconfigured_off:
            for key in ('current_cap', 'acceleration', 'velocity'):
                assumed[key] = state[key].copy()
            assumed['current_cap'][off] = np.broadcast_to(profile['caps'], (16,))[off]
            assumed['acceleration'][off] = assumed['velocity'][off] = 0
            assumed['goal'][off] = expected[off] = actual[off]
        errors, _ = checked.health(assumed, expected, **profile)
        if np.max(errors) > .12:
            raise RuntimeError('Recovery tracking exceeded 0.12 rad')
        if snapshot_check is not None:
            unaffected = actual.copy()
            unaffected[off] = prior[off]
            snapshot_check(dict(state, position=unaffected))
        return errors

    def return_path(hold):
        nonlocal deadline
        ORIGINAL_VALIDATOR(hold, hold, bus.entry_anchor)
        distance = int(np.max(abs(command-hold)))
        count = math.ceil(distance / step)
        subdivisions = math.ceil(step / 2)
        dense_count = count * subdivisions
        rows = []
        previous = hold
        for index in range(1, dense_count+1):
            row = np.rint(hold+(command-hold)*(index/dense_count)).astype(int)
            ORIGINAL_VALIDATOR(row, previous, bus.entry_anchor)
            previous = row
            if index % subdivisions == 0:
                rows.append(row)
        # Account for one bounded full read per packet as well as motion time.
        budget = RECOVERY_SECONDS + count * max(period, .2)
        deadline = max(deadline, began + budget)
        if extend_deadline is not None:
            extend_deadline(budget)
        event.update(max_return_distance_ticks=distance, return_step_limit_ticks=step,
                     return_period_s=period, rate_samples=rate_samples,
                     return_budget_s=deadline-began)
        return rows

    try:
        profile = bus.checked_control_profile
        first = read()
        torque = first['torque'].copy()
        watchdog = first['watchdog'].copy()
        off = np.flatnonzero(torque == 0)
        on = np.flatnonzero(torque == 1)
        expired = np.flatnonzero(watchdog == 255)
        needs_arm = np.flatnonzero(watchdog != 25)
        if (not len(on) or len(on)+len(off) != 16 or not (len(off) or len(expired))
                or np.any(~np.isin(watchdog, (0,25,255)))
                or np.any(watchdog[on] == 0)):
            raise RuntimeError('Unexpected hand-wide release or watchdog state')
        start = command.copy()
        start[off] = first['position'][off]
        event.update(off_ids=(off+1).tolist(), expired_watchdog_ids=(expired+1).tolist(),
                     initial_position=first['position'].tolist(),
                     displacement_from_last_sample_ticks=(first['position'][off]-prior[off]).tolist())
        verify(first, torque, watchdog, command, allow_unconfigured_off=True)
        step, period, rate_samples = recent_motion_pace(report)
        rows = return_path(start)
        bus.verify_reset_config(off, start, command, deadline)
        original_start = start.copy()
        settle_reads = event['off_position_confirmation'] = []
        settle_until = min(deadline, now() + OFF_SETTLE_S)
        while True:
            fresh = read()
            verify(fresh, torque, watchdog, command, allow_unconfigured_off=True)
            if np.any(abs(fresh['position'][expired]-command[expired])[torque[expired] == 1]
                      > MAX_EXPIRED_LAG_TICKS):
                raise RuntimeError('Expired powered joint lag exceeds its limit')
            actual = pose.encoder_vector(fresh['position'])
            drift = actual[off]-start[off]
            settle_reads.append(dict(position=actual[off].tolist(), drift_ticks=drift.tolist()))
            if now() >= settle_until:
                raise RuntimeError(f'OFF position did not settle within {OFF_SETTLE_S*1000:.0f}ms; no torque enable')
            if np.all(abs(drift) <= 1):
                break
            start[off] = actual[off]
            ORIGINAL_VALIDATOR(start, start, bus.entry_anchor)
            sleep(min(.02, max(0., settle_until-now())))
        if not np.array_equal(start, original_start):
            rows = return_path(start)
            bus.verify_reset_config(off, start, command, deadline)
            fresh = read()
            verify(fresh, torque, watchdog, command, allow_unconfigured_off=True)
            if np.any(abs(fresh['position'][off]-start[off]) > 1):
                raise RuntimeError('Settled OFF position changed before preload')

        print('부분 복구 시작. 손을 떼세요. SPACE/Q/Esc: 중단/OFF.', flush=True)
        write('watchdog', expired, 0)
        watchdog[expired] = 0
        verify(read(), torque, watchdog, command, allow_unconfigured_off=True)
        write('watchdog', needs_arm, 25)
        watchdog[:] = 25
        fresh = read()
        verify(fresh, torque, watchdog, command, allow_unconfigured_off=True)
        write('current_cap', off, 450)
        for field in ('acceleration', 'velocity'):
            write(field, off[fresh[field][off] != 0], 0)
        requested_preload = start.copy()
        write('goal', off, requested_preload[off])

        def confirm_preload(state):
            candidate = start.copy()
            candidate[off] = pose.encoder_vector(state['goal'])[off]
            actual = pose.encoder_vector(state['position'])[off]
            if np.any(abs(candidate[off]-start[off]) > 1):
                raise RuntimeError('OFF preload goal readback differs by more than one tick')
            if (np.any(abs(actual-start[off]) > 1)
                    or np.any(abs(actual-candidate[off]) > 1)):
                raise RuntimeError('OFF position changed before torque enable')
            verify(state, torque, watchdog, candidate)
            return candidate

        previous_candidate = None
        for _ in range(3):
            candidate = confirm_preload(read())
            if np.array_equal(candidate, previous_candidate):
                break
            previous_candidate = candidate
        else:
            raise RuntimeError('OFF preload goal did not stabilize on consecutive reads')
        if not np.array_equal(candidate, start):
            ORIGINAL_VALIDATOR(candidate, start, bus.entry_anchor)
            rows = return_path(candidate)
            bus.verify_reset_config(off, candidate, command, deadline)
            if not np.array_equal(confirm_preload(read()), candidate):
                raise RuntimeError('OFF preload goal changed before torque enable')
            event['preload_readback_shift_ticks'] = {
                str(i+1): int(candidate[i]-start[i])
                for i in off if candidate[i] != start[i]
            }
            start = candidate
        write('torque', off, 1)
        torque[:] = 1
        enable_reads = event['enable_goal_readbacks'] = []
        previous_enabled = None
        for _ in range(3):
            state = read()
            observed = pose.encoder_vector(state['goal'])
            # Check both pre-enable references, including any OFF preload readback shift.
            admitted = ((abs(observed[off] - start[off]) <= ENABLE_GOAL_READBACK_TICKS)
                        & (abs(observed[off] - requested_preload[off]) <= ENABLE_GOAL_READBACK_TICKS))
            enabled = start.copy()
            enabled[off] = np.where(admitted, observed[off], start[off])
            # This is a goal read from the motor. The checked return path below
            # still limits each transmitted step and must stay in bounds.
            ORIGINAL_VALIDATOR(enabled, enabled, bus.entry_anchor)
            if np.any(pose.outside_excess(enabled) > pose.outside_excess(start) + 1e-9):
                raise RuntimeError('Goal shifted farther outside joint limits on torque enable')
            verify(state, torque, watchdog, enabled)
            enable_reads.append(enabled[off].tolist())
            if (np.any(abs(state['position'][off]-enabled[off]) > ENABLE_GOAL_READBACK_TICKS)
                    or np.any(abs(state['position'][off]-start[off]) > 4)):
                raise RuntimeError('Position shifted on torque enable')
            if np.array_equal(enabled, previous_enabled):
                break
            previous_enabled = enabled
        else:
            raise RuntimeError('Goal readback did not settle after torque enable')
        if not np.array_equal(enabled, start):
            rows = return_path(enabled)
            start = enabled

        previous = start
        progress = GoalAwareProgress()
        for row in rows:
            cycle = now()
            progress.check(phase, off, previous, state['position'], cycle)
            if np.max(abs(state['position']-row))*checked.TICK > .12:
                raise RuntimeError('Recovery next step exceeds 0.12 rad tracking')
            write('goal', off, row[off])
            state = read()
            verify(state, torque, watchdog, row)
            delay = period - (now() - cycle)
            if delay > 0:
                sleep(delay)
            previous = row
        state = read()
        errors = verify(state, torque, watchdog, command)
        if len(off):
            settled = 0
            settle_deadline = now() + 2.
            while now() < settle_deadline:
                lag = np.max(abs(state['position'][off]-command[off]))
                settled = settled + 1 if lag <= MAX_EXPIRED_LAG_TICKS else 0
                if settled == 2:
                    break
                sleep(min(RETURN_PERIOD, max(0., settle_deadline-now())))
                state = read()
                errors = verify(state, torque, watchdog, command)
            else:
                raise RuntimeError('Recovered joints did not approach the held goal within 2 seconds')
        if snapshot_check is not None:
            snapshot_check(state)
        if report.get('completed_goals', 0) != completed or not np.array_equal(bus.last_goal_command, command):
            raise RuntimeError('Original command changed during recovery')
        bus.cancel_callback()
        bus.last_reviewed_state = state
        event.update(status='resumed', return_steps=len(rows), completed_goals_after=completed)
        print('복구 확인. 중단 직전 목표에서 원래 경로를 이어갑니다.', flush=True)
        return state, errors
    except BaseException as exc:
        event.update(status='stopped', error=str(exc))
        raise
    finally:
        bus._in_partial_recovery = False


def sample(bus, command, report, phase, **kwargs):
    bus._detect_partial = True
    try:
        return pause.sample(bus, command, report, phase, **kwargs)
    except Exception as exc:
        failure = exc
        while not isinstance(failure, PartialState) and failure.__cause__ is not None:
            failure = failure.__cause__
        if not isinstance(failure, PartialState):
            raise
    finally:
        bus._detect_partial = False
    return restore(bus, command, report, phase, **kwargs)


class RecoveryKeyboard(keyboard.KeyboardRotationSequence):
    def request_axis(self, axis):
        if getattr(self.bus, '_in_partial_recovery', False):
            return False
        return super().request_axis(axis)

    def metadata(self):
        return dict(super().metadata(), partial_torque_recovery_enabled=True,
                    partial_recovery_base_budget_seconds=RECOVERY_SECONDS)


@contextmanager
def recovery_entry():
    normal = keyboard.PauseBus, keyboard.sample, keyboard.KeyboardRotationSequence
    keyboard.PauseBus, keyboard.sample, keyboard.KeyboardRotationSequence = RecoveryBus, sample, RecoveryKeyboard
    try:
        yield
    finally:
        keyboard.PauseBus, keyboard.sample, keyboard.KeyboardRotationSequence = normal


def main(argv=None):
    with recovery_entry():
        return keyboard.main(argv)


if __name__ == '__main__':
    raise SystemExit(main())
