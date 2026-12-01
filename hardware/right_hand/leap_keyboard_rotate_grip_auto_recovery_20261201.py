"""A/B rotation trial with bounded recovery of a partially interrupted hand."""
from contextlib import contextmanager
import time

import numpy as np

import grip_pause_resume_10s_trial_20261125 as pause
import leap_keyboard_rotate_grip_20261125 as keyboard
import leap_measured_grip_hold_20261117 as pose
import sequence_flip_checked as checked
from speed_trial_state_observer_20261125 import ObservedPauseBus
from vertical_speed_trial_plan_20261125 import ORIGINAL_VALIDATOR

MAX_RETURN_TICKS = 96
MAX_EXPIRED_LAG_TICKS = 20
RECOVERY_SECONDS = 6.0
RETURN_PERIOD = .075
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


def restore(bus, command, report, phase, *, snapshot_check=None,
            now=time.perf_counter, sleep=time.sleep):
    if 'partial_torque_recovery' in report:
        raise RuntimeError('Partial torque or watchdog fault repeated in the same session')
    if (not bus.controlled or bus.read_only or bus._shutdown_started or bus._motion_paused
            or 'accepted_start_goal' not in report
            or not np.array_equal(command, bus.last_goal_command)):
        raise RuntimeError('No active checked target to recover')
    prior = pose.encoder_vector(bus.last_reviewed_state['position'])
    command = pose.encoder_vector(command)
    completed = report.get('completed_goals', 0)
    deadline = now() + RECOVERY_SECONDS
    event = report['partial_torque_recovery'] = dict(status='checking', phase=phase,
        held_command=command.tolist(), completed_goals_before=completed, writes=[])
    bus._in_partial_recovery = True

    def read():
        bus.cancel_callback()
        if now() >= deadline:
            raise RuntimeError('Partial recovery exceeded 6 seconds')
        return bus.recovery_read(deadline)

    def write(field, indices, value):
        values = np.broadcast_to(value, (len(indices),))
        bus.recovery_write(field, indices, values, deadline)

    def verify(state, torque, watchdog, goals, *, allow_unconfigured_off=False):
        if (not np.array_equal(state['torque'], torque)
                or not np.array_equal(state['watchdog'], watchdog)
                or not np.array_equal(state['goal'][torque == 1], goals[torque == 1])):
            raise RuntimeError('Torque/watchdog/goal readback changed during recovery')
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
                     initial_position=first['position'].tolist())
        verify(first, torque, watchdog, command, allow_unconfigured_off=True)
        if (np.any(abs(first['position'][off]-prior[off]) > MAX_RETURN_TICKS)
                or np.any(abs(start-command) > MAX_RETURN_TICKS)):
            raise RuntimeError('OFF joint moved beyond the 96-tick recovery range')
        count = (int(np.max(abs(command-start))) + 1) // 2
        rows = [np.rint(start+(command-start)*(index/count)).astype(int)
                for index in range(1, count+1)]
        previous = start
        for row in rows:
            ORIGINAL_VALIDATOR(row, previous, bus.entry_anchor)
            previous = row
        bus.verify_reset_config(off, start, command, deadline)
        fresh = read()
        verify(fresh, torque, watchdog, command, allow_unconfigured_off=True)
        if (np.any(abs(fresh['position'][off]-start[off]) > 1)
                or np.any(abs(fresh['position'][expired]-command[expired])[torque[expired] == 1]
                          > MAX_EXPIRED_LAG_TICKS)):
            raise RuntimeError('OFF preload drift or expired joint lag exceeds its limit')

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
        write('goal', off, start[off])
        for _ in range(2):
            state = read()
            verify(state, torque, watchdog, start)
            if np.any(abs(state['position'][off]-start[off]) > 1):
                raise RuntimeError('OFF position changed before torque enable')
        write('torque', off, 1)
        torque[:] = 1
        for _ in range(2):
            state = read()
            verify(state, torque, watchdog, start)
            if np.any(abs(state['position'][off]-start[off]) > 4):
                raise RuntimeError('Position shifted on torque enable')

        previous = start
        for row in rows:
            if np.max(abs(state['position']-row))*checked.TICK > .12:
                raise RuntimeError('Recovery next step exceeds 0.12 rad tracking')
            write('goal', off, row[off])
            sleep(RETURN_PERIOD)
            state = read()
            verify(state, torque, watchdog, row)
            previous = row
        state = read()
        errors, _ = checked.health(state, command, **profile)
        if np.max(errors) > .12 or not np.array_equal(previous, command):
            raise RuntimeError('Previous target not confirmed')
        if snapshot_check is not None:
            snapshot_check(state)
        if report.get('completed_goals', 0) != completed or not np.array_equal(bus.last_goal_command, command):
            raise RuntimeError('Original command changed during recovery')
        bus.cancel_callback()
        bus.last_reviewed_state = state
        event.update(status='resumed', return_steps=count, completed_goals_after=completed)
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
                    partial_recovery_seconds=RECOVERY_SECONDS)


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
