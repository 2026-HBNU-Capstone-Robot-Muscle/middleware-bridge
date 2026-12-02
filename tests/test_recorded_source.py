"""Replay both pinned real trajectories through the unchanged guarded loop."""
import contextlib
import io
import json
import os
from pathlib import Path
from queue import Queue
import sys
import tempfile
from threading import Event
import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/control/leap_hand_control'))
from leap_hand_control.recorded_assets import RecordedAssets, MANIFEST_PATH


class IdleTelemetryTests(unittest.TestCase):
    def test_reordered_sync_preserves_motor_ids_and_reports_partial_replies(self):
        from unittest.mock import Mock
        from leap_hand_control.recorded_runtime import full_sync_snapshot
        bus = Mock()
        bus.packet.syncReadTx.return_value = 0
        order = list(range(10, 17)) + list(range(1, 10))
        for missing in (None, 1):
            trace = {}
            def read(port, motor, size):
                if motor == missing:
                    return [], -3001, 0
                return bytes([motor]) + bytes(size - 1), 0, 0
            bus.packet.readRx.side_effect = read
            if missing is None:
                state = full_sync_snapshot(bus, [('torque',64,1)], first_id=10, trace=trace)
                self.assertEqual(state['torque'].tolist(), list(range(1,17)))
                self.assertEqual(trace['completed_ids'], order)
            else:
                with self.assertRaisesRegex(TimeoutError, 'ID1 Sync READ'):
                    full_sync_snapshot(bus, [('torque',64,1)], first_id=10, trace=trace)
                self.assertEqual(trace['completed_ids'], list(range(10,17)))
            bus.packet.syncReadTx.assert_called_with(bus.port, 64, 83, order, 16, False)

    def test_silent_handle_recovery_requires_same_adapter_and_only_runs_once(self):
        from unittest.mock import Mock
        from leap_hand_control.recorded_runtime import reopen_silent_adapter
        adapter = NS(device='COM7', vid=0x0403, pid=0x6014, serial_number='FTBENPSAA')
        for mode in ('reopen', 'received', 'wrong_port', 'swapped', 'cancelled', 'open_failed'):
            with self.subTest(mode=mode):
                serial = Mock(port='COM7', baudrate=1000000, is_open=True)
                bus = NS(port=NS(ser=serial, is_using=False), report={'port':'COM7'},
                         _motion_paused=True, _shutdown_started=False, controlled=True,
                         read_only=False, cancel_callback=Mock())
                ports = Mock(side_effect=[[adapter], [adapter]])
                attempts = [dict(attempt=i, communication=-3001, device_error=0,
                                 quiet={'discarded_bytes':0},
                                 details={'reason':'ID1 Sync READ comm=-3001'})
                            for i in range(1, 13)]
                event = {'attempts':attempts + [{'attempt':13}]}
                if mode == 'received':
                    attempts[5]['details'] = {'completed_ids':[1], 'first_incomplete_id':2}
                elif mode == 'wrong_port':
                    ports.side_effect = [[]]
                elif mode == 'swapped':
                    ports.side_effect = [[adapter], []]
                elif mode == 'cancelled':
                    bus.cancel_callback.side_effect = RuntimeError('operator stop')
                elif mode == 'open_failed':
                    serial.open.side_effect = OSError('port busy')
                if mode in ('swapped', 'cancelled', 'open_failed'):
                    with self.assertRaises((RuntimeError, OSError)):
                        reopen_silent_adapter(bus, event, ports)
                else:
                    reopen_silent_adapter(bus, event, ports)
                reopen_silent_adapter(bus, event, ports)
                if mode in ('reopen', 'swapped', 'open_failed'):
                    serial.open.assert_called_once_with()
                    self.assertEqual(serial.close.call_count, 2 if mode == 'swapped' else 1)
                else:
                    serial.open.assert_not_called()
                    serial.close.assert_not_called()
                serial.write.assert_not_called()

    def test_one_request_and_all_sixteen_checked_replies(self):
        from unittest.mock import Mock
        from leap_hand_control.recorded_runtime import full_sync_snapshot
        for failure in ('none', 'timeout', 'device', 'partial'):
            with self.subTest(failure=failure):
                bus = Mock()
                bus.packet.syncReadTx.return_value = 0
                def read(port, motor, size):
                    if motor == 9 and failure != 'none':
                        return ([], -3001, 0) if failure == 'timeout' else ([], 0, int(failure == 'device'))
                    return [motor] + [0] * 82, 0, 0
                bus.packet.readRx.side_effect = read
                if failure == 'none':
                    sample = full_sync_snapshot(bus, [('torque', 64, 1)])
                    self.assertEqual(sample['torque'].tolist(), list(range(1, 17)))
                else:
                    error = TimeoutError if failure == 'timeout' else RuntimeError
                    with self.assertRaisesRegex(error, 'ID9'):
                        full_sync_snapshot(bus, [('torque', 64, 1)])
                bus.packet.syncReadTx.assert_called_once_with(bus.port, 64, 83, list(range(1, 17)), 16, False)
                self.assertFalse(bus.port.is_using)


class TorqueVerificationTests(unittest.TestCase):
    def test_requires_sixteen_zero_torque_replies(self):
        from unittest.mock import Mock
        from leap_hand_control.recorded_runtime import verify_sync_off
        fields = [('torque', 64, 1), ('error', 70, 1)]
        for mode in ('all_off', 'torque_on', 'hardware_error', 'missing_13'):
            with self.subTest(mode=mode):
                bus, report = Mock(), {}
                bus.packet.syncReadTx.return_value = 0
                def read(port, motor, size):
                    if motor == 13 and mode == 'missing_13':
                        return [], -3001, 0
                    data = bytearray(size)
                    if motor == 13:
                        data[0] = mode == 'torque_on'
                        data[6] = mode == 'hardware_error'
                    return data, 0, 0
                bus.packet.readRx.side_effect = read
                unknown = verify_sync_off(bus, fields, report)
                expected = [] if mode == 'all_off' else [13]
                if mode == 'missing_13':
                    expected = list(range(1, 17))
                self.assertEqual(unknown, expected)
                self.assertEqual(report['independent_shutdown_checks'][0]['verified'], not expected)


class AssetRejectionTests(unittest.TestCase):
    def test_edited_manifest_rejected_before_external_code_import(self):
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder)/MANIFEST_PATH
            target.parent.mkdir(parents=True)
            target.write_text('{}', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'pinned'):
                RecordedAssets(folder)


def fake_sync_transport(bus, fields):
    bus.port = NS(setPacketTimeoutMillis=lambda ms: None, is_using=False)
    bus.packet.syncReadTx = lambda *args: 0
    def read(port, motor, size):
        payload = bytearray(size)
        for key, address, width in fields:
            value = int(bus.state[key][motor-1]) % (1 << (8*width))
            payload[address-64:address-64+width] = value.to_bytes(width, 'little')
        return payload, 0, 0
    bus.packet.readRx = read


class SourceReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(os.environ.get('RIGHT_HAND_SOURCE_ROOT',
            ROOT/'hardware/right_hand'))
        if not root.is_dir():
            raise unittest.SkipTest('Set RIGHT_HAND_SOURCE_ROOT to the pinned right-hand package.')
        cls.assets = RecordedAssets(root)
        cls.pose, cls.plan = cls.assets.import_controller()
        from test_measured_grip_hold_20261117 import FakeBus, Clock, state
        cls.FakeBus, cls.Clock, cls.make_state = FakeBus, Clock, staticmethod(state)

    def test_changed_recovery_pin_is_rejected_before_controller_import(self):
        from leap_hand_control.recorded_assets import RECOVERY_SOURCE_HASHES
        first = next(iter(RECOVERY_SOURCE_HASHES))
        with patch.dict(RECOVERY_SOURCE_HASHES, {first:'0'*64}), \
                patch('leap_hand_control.recorded_assets.importlib.import_module') as loader:
            with self.assertRaisesRegex(ValueError, 'communication recovery source hash'):
                RecordedAssets(self.assets.root)
            loader.assert_not_called()

    def test_actual_H_then_V_arrays_one_enable_no_OFF_at_completion(self):
        from leap_hand_control.recorded_runtime import CommandSequence
        initial = self.make_state(0)
        initial['position'] = self.assets.grip.copy()
        initial['goal'] = self.assets.grip.copy()
        pose, assets = self.pose, self.assets
        goals, phase_bounds, completion_samples = [], [], []

        class Bus(self.FakeBus):
            def write(bus, address, size, values):
                if address == 116:
                    pose.validate_goal_return(values,bus.last_goal_command,bus.entry_anchor)
                    goals.append((bus.report.get('phase', ''), np.asarray(values).copy()))
                    phase_bounds.append((bus.report.get('phase', ''), pose.bounds()[1].copy()))
                super().write(address, size, values)

        bus = Bus(initial)
        pending, done = Queue(), []
        clock = self.Clock()

        def completed(token):
            done.append(token)
            completion_samples.append(bus.report['samples'][-3:])
            # Completion is observed while the same controller still has torque.
            self.assertTrue(np.all(bus.state['torque']))
            self.assertFalse(bus.report.get('all_torque_off_verified', False))
            if token == 1:
                pending.put((2, 'vertical'))

        sequence = CommandSequence(assets, pose, self.plan, (1, 'horizontal'),
                                   pending, bus.report, completed)
        sequence.bus = bus

        def cancel():
            if done == [1, 2]:
                raise pose.OperatorStop()

        # The fake bus has zero transfer time. Use its virtual clock for the
        # source read-age check too; host scheduling is not simulated I/O.
        with sequence.runtime_limits(), patch('sequence_flip_checked.time',NS(monotonic=clock.now)), \
                contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(pose.OperatorStop):
                pose.run_pose(bus, initial, initial['position'], sequence.rows(initial['position']),
                    bus.report, cancel, sequence=sequence, limit=float('inf'),
                    now=clock.now, sleep=clock.sleep)
        h = np.array([q for phase, q in goals if phase.startswith('ros_1_h_')])
        v = np.array([q for phase, q in goals if phase.startswith('ros_2_v_')])
        np.testing.assert_array_equal(h, assets.goals['horizontal'])
        np.testing.assert_array_equal(v, assets.goals['vertical'])
        self.assertEqual(done, [1, 2])
        self.assertEqual(bus.report['planned_goals'], len(sequence.rows_list))
        self.assertEqual(sum(a == 64 and np.all(q) for a, q in bus.writes), 1)
        last_goal = max(i for i, (a, _) in enumerate(bus.writes) if a == 116)
        self.assertTrue(all(i > last_goal for i, (a, q) in enumerate(bus.writes)
                            if a == 64 and not np.any(q)))
        self.assertTrue(bus.report['all_torque_off_verified'])
        self.assertTrue(bus.report['settings_restored'])
        native = self.plan.ORIGINAL_BOUNDS()[1]
        self.assertTrue(all(np.array_equal(high, native) for phase, high in phase_bounds
                            if phase.startswith('ros_2_v_')))
        self.assertTrue(any(high[13] > native[13] for phase, high in phase_bounds
                            if phase.startswith('ros_1_h_')))
        self.assertIs(pose.bounds, self.plan.ORIGINAL_BOUNDS)
        steps=np.max(abs(np.diff(np.vstack([assets.grip,*[q for _,q in goals]]),axis=0)),axis=1)
        self.assertLessEqual(steps.max(),6)
        self.assertGreater(steps.max(),2)
        entry=np.asarray([p.startswith('ros_entry_') for p,_ in goals])
        self.assertLessEqual(steps[entry].max(),2)
        import goal_readback_confirmation as readback
        self.assertEqual(readback.MAX_STEP_TICKS,2)
        self.assertIs(pose.validate_goal_return,sequence.speed.ORIGINAL_VALIDATOR)
        for token, samples in zip((1, 2), completion_samples):
            self.assertEqual(len(samples), 3)
            self.assertTrue(all(s['phase'] == f'ros_{token}_G_hold' for s in samples))

    def test_speed_export_matches_standalone_fast_return_selection(self):
        import hashlib
        from leap_keyboard_rotate_grip_fast_return_3x_20261201 import retime_horizontal_return
        base=self.assets.lock_root/'right_hand_rotation_20261125/rotation_3x_with_recovery'
        for axis in ('horizontal','vertical'):
            path=base/axis/'candidate.npz'
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),
                self.assets.manifest['source_axis_candidate_sha256'][axis])
            with np.load(path,allow_pickle=False) as data:
                labels=data['phases']
                selected=np.asarray([str(p).startswith('trial_'+axis+'_') for p in labels])
                goals = data['goals'][selected]
                if axis == 'horizontal':
                    with np.load(self.assets.root/'right_hand_rotation_20261125/middleware_speed_rotation/candidate.npz') as original:
                        n = self.assets.manifest['horizontal_goals']
                        indices = original['source_indices'][:n]
                    goals = retime_horizontal_return(dict(rows=goals,
                        dense=self.assets.dense_goals[axis], indices=indices,
                        labels=labels[selected].tolist()))['rows']
                np.testing.assert_array_equal(self.assets.goals[axis], goals)
                np.testing.assert_array_equal(self.assets.step_limits[axis], np.full(len(goals), 6))

    def test_fast_grip_trial_changes_only_bounded_grip_phases(self):
        from leap_hand_control.recorded_runtime import CommandSequence
        from leap_keyboard_rotate_grip_fast_entry_3x_20261201 import FAST_ENTRY_PHASES
        from leap_keyboard_rotate_grip_fast_return_10x_20261201 import (
            SLOW_SEATING_PHASES, VERTICAL_MIDDLE_PHASE)
        with patch.object(RecordedAssets, '_lead_vertical_thumb'):
            faster = RecordedAssets(self.assets.lock_root, fast_grip_trial=True)
            with patch.object(RecordedAssets, '_compact_grip_return'):
                prior_trial = RecordedAssets(self.assets.lock_root, fast_grip_trial=True)
        baseline = self.assets
        self.assertEqual((len(faster.goals['horizontal']), len(faster.goals['vertical'])), (1973, 1931))
        for kind, changed in (('horizontal', SLOW_SEATING_PHASES),
                              ('vertical', {VERTICAL_MIDDLE_PHASE})):
            if kind == 'horizontal':
                changed = set(changed) | {'trial_horizontal_return_fixed_grip_hold'}
            untouched = lambda assets: assets.goals[kind][[
                label not in changed for label in assets._compiled(kind)['labels']]]
            np.testing.assert_array_equal(untouched(baseline), untouched(prior_trial))
            np.testing.assert_array_equal(faster.goals[kind][-1], baseline.grip)

        for kind, shorter in (
            ('horizontal', {'h_return_fixed_grip_close_index_lead', 'h_return_fixed_grip_close',
                            'h_return_fixed_grip_hold'}),
            ('vertical', {'v_direct_forward_pitch_source_stage_11_loaded_new_pose_hold',
                          'v_direct_return_lower_index_middle_receiving',
                          'v_direct_return_thumb_lower_before_support',
                          'v_direct_return_final_taught_1_index_lead', 'v_direct_return_final_taught_1'}),
        ):
            old, new = prior_trial.phases[kind], faster.phases[kind]
            np.testing.assert_array_equal(prior_trial.source_indices[kind][~np.isin(old, list(shorter))],
                                          faster.source_indices[kind][~np.isin(new, list(shorter))])
            for phase in shorter:
                self.assertLess(sum(new == phase), sum(old == phase))
                np.testing.assert_array_equal(faster.goals[kind][new == phase][[0, -1]],
                                              prior_trial.goals[kind][old == phase][[0, -1]])
                if phase.endswith('_hold'):
                    self.assertEqual(sum(new == phase), 24)
        start = baseline.grip.copy()
        start[1] -= 65
        slow = CommandSequence(baseline, self.pose, self.plan, (1,'grip'), Queue(), {}, lambda _:None)
        fast = CommandSequence(faster, self.pose, self.plan, (1,'grip'), Queue(), {}, lambda _:None)
        self.assertLess(len(fast.rows(start)), len(slow.rows(start)))
        with fast.runtime_limits():
            previous = start
            for index, goal in enumerate(fast.rows_list):
                phase = fast.phase(index, True).removeprefix('ros_entry_')
                self.assertLessEqual(np.max(abs(goal-previous)), 6 if phase in FAST_ENTRY_PHASES else 2)
                fast.validate_packet(goal, previous, start)
                previous = goal
        np.testing.assert_array_equal(previous, baseline.grip)

    def test_taught_thumb_leads_and_rejoins_vertical_trajectory(self):
        with patch.object(RecordedAssets, '_lead_vertical_thumb'):
            baseline = RecordedAssets(self.assets.lock_root, fast_grip_trial=True)
        trial = RecordedAssets(self.assets.lock_root, fast_grip_trial=True)
        phase = trial.phases['vertical']
        q = trial.goals['vertical']
        old_phase = baseline.phases['vertical']
        old_q = baseline.goals['vertical']
        lead = np.flatnonzero(phase == 'v_direct_forward_taught_thumb_lead')
        approach = phase == 'v_direct_forward_index_middle_to_pitch_start'
        lower = phase == 'v_direct_forward_pitch_thumb_lower_first'
        taught = np.array([2715, 3149, 3193, 2611])
        self.assertGreater(len(lead), 6)
        self.assertTrue(np.all(q[lead, 4:] == q[lead[0]-1, 4:]))
        np.testing.assert_array_equal(trial.step_limits['vertical'][lead], 6)
        self.assertEqual(np.max(abs(np.diff(q[lead[0]-1:lead[-1]+1], axis=0))), 6)
        self.assertTrue(np.all(q[lead[-6:], :4] == taught))
        self.assertTrue(np.all(q[approach, :4] == taught))
        np.testing.assert_array_equal(trial.step_limits['vertical'][approach], 4)
        steps = np.max(abs(np.diff(np.vstack([trial.grip, q]), axis=0)), axis=1)
        self.assertEqual(np.max(steps[approach]), 4)
        source = trial.source_indices['vertical'][approach] - (len(trial.dense_goals['vertical'])
                 - len(baseline.dense_goals['vertical']))
        np.testing.assert_array_equal(q[approach, 4:], baseline.dense_goals['vertical'][source, 4:])
        np.testing.assert_array_equal(q[approach, 4:][[0, -1]],
                                      old_q[old_phase == phase[approach][0], 4:][[0, -1]])
        np.testing.assert_array_equal(q[lower][-1], old_q[old_phase == phase[lower][0]][-1])
        np.testing.assert_array_equal(q[np.arange(len(q)) > np.flatnonzero(lower)[-1]],
                                      old_q[np.arange(len(old_q)) > np.flatnonzero(
                                          old_phase == phase[lower][0])[-1]])

    def test_fast_packet_requires_exact_next_target_and_cannot_run_in_entry_or_hold(self):
        from leap_hand_control.recorded_runtime import CommandSequence
        import goal_readback_confirmation as readback
        pose=self.pose
        sequence=CommandSequence(self.assets,pose,self.plan,(1,'horizontal'),Queue(),{},lambda token:None)
        rows=sequence.rows(self.assets.grip)
        changes=np.max(abs(np.diff(np.vstack([self.assets.grip,rows]),axis=0)),axis=1)
        index=int(np.flatnonzero(changes>2)[0])
        old=rows[index-1]
        with sequence.runtime_limits():
            sequence.phase(index,True)
            np.testing.assert_array_equal(pose.validate_goal_return(rows[index],old,self.assets.grip),rows[index])
            wrong=rows[index].copy();wrong[0]+=1
            with self.assertRaises(RuntimeError):pose.validate_goal_return(wrong,old,self.assets.grip)
            wrong=old.copy();wrong[0]+=7
            with self.assertRaises(RuntimeError):pose.validate_goal_return(wrong,old,self.assets.grip)
            sequence.phase(0,True)
            with self.assertRaises(RuntimeError):pose.validate_goal_return(rows[index],old,self.assets.grip)
            sequence.phase(len(rows),False)
            with self.assertRaises(RuntimeError):pose.validate_goal_return(rows[index],old,self.assets.grip)
        self.assertEqual(readback.MAX_STEP_TICKS,2)
        self.assertIs(pose.validate_goal_return,sequence.speed.ORIGINAL_VALIDATOR)

    def test_final_G_health_failure_does_not_complete_the_request(self):
        from leap_hand_control.recorded_runtime import CommandSequence
        initial = self.make_state(1)
        initial['position'] = self.assets.grip.copy()
        initial['goal'] = self.assets.grip.copy()

        class Bus(self.FakeBus):
            def snapshot(bus):
                result = super().snapshot()
                if bus.report.get('phase') == 'ros_1_G_hold' and np.any(result['torque']):
                    result['current'][0] = 600
                return result

        bus, done, clock = Bus(initial), [], self.Clock()
        sequence = CommandSequence(self.assets, self.pose, self.plan, (1, 'grip'),
                                   Queue(), bus.report, done.append)
        sequence.bus = bus
        with sequence.runtime_limits(), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, 'measured current'):
                self.pose.run_pose(bus, initial, initial['goal'], sequence.rows(initial['goal']),
                    bus.report, lambda: None, sequence=sequence, limit=float('inf'),
                    now=clock.now, sleep=clock.sleep)
        self.assertEqual(done, [])
        self.assertTrue(bus.report['all_torque_off_verified'])
        self.assertTrue(bus.report['settings_restored'])

    def test_three_leg_face_route_preserves_all_source_rows_and_only_completes_at_end(self):
        from leap_hand_control.recorded_runtime import CommandSequence
        initial = self.make_state(1)
        initial['position'] = self.assets.grip.copy()
        initial['goal'] = self.assets.grip.copy()
        done, goals = [], []
        pose = self.pose
        class Bus(self.FakeBus):
            def write(bus, address, size, values):
                if address == 116:
                    pose.validate_goal_return(values,bus.last_goal_command,bus.entry_anchor)
                    self.assertFalse(done)
                    goals.append((bus.report.get('phase', ''), np.array(values).copy()))
                super().write(address, size, values)
        bus, clock = Bus(initial), self.Clock()
        kinds = ('horizontal', 'horizontal', 'vertical')
        sequence = CommandSequence(self.assets, pose, self.plan, (1, kinds), Queue(), bus.report, done.append)
        sequence.bus = bus
        def cancel():
            if done:
                raise pose.OperatorStop()
        with sequence.runtime_limits(), patch('sequence_flip_checked.time',NS(monotonic=clock.now)), \
                contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(pose.OperatorStop):
                pose.run_pose(bus, initial, initial['goal'], sequence.rows(initial['goal']),
                    bus.report, cancel, sequence=sequence, limit=float('inf'),
                    now=clock.now, sleep=clock.sleep)
        for i, kind in enumerate(kinds):
            short = 'h' if kind == 'horizontal' else 'v'
            actual = np.array([q for phase, q in goals if phase.startswith(f'ros_1_leg_{i}_{short}_')])
            np.testing.assert_array_equal(actual, self.assets.goals[kind])
        self.assertEqual(done, [1])
        self.assertGreater(clock.t, 500.)
        joins = [s for s in bus.report['samples'] if s['phase'].startswith('ros_1_join_G_')]
        self.assertEqual(len(joins), 8)
        self.assertTrue(all(s['goal'] == self.assets.grip.tolist() for s in joins))
        self.assertEqual(sum(a == 64 and not np.any(q) for a, q in bus.writes), 1)
        self.assertTrue(bus.report['all_torque_off_verified'])
        self.assertTrue(bus.report['settings_restored'])

    def test_intermediate_G_fault_blocks_the_next_route_leg(self):
        from leap_hand_control.recorded_runtime import CommandSequence
        initial = self.make_state(1)
        initial['position'] = self.assets.grip.copy()
        initial['goal'] = self.assets.grip.copy()
        goals, done = [], []
        class Bus(self.FakeBus):
            def snapshot(bus):
                state = super().snapshot()
                if bus.report.get('phase') == 'ros_1_join_G_1' and np.any(state['torque']):
                    state['current'][0] = 600
                return state
            def write(bus, address, size, values):
                if address == 116:
                    goals.append(bus.report.get('phase', ''))
                super().write(address, size, values)
        bus, clock = Bus(initial), self.Clock()
        sequence = CommandSequence(self.assets, self.pose, self.plan, (1, ('grip', 'vertical')),
                                   Queue(), bus.report, done.append)
        sequence.bus = bus
        with sequence.runtime_limits(), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, 'measured current'):
                self.pose.run_pose(bus, initial, initial['goal'], sequence.rows(initial['goal']),
                    bus.report, lambda: None, sequence=sequence, limit=float('inf'),
                    now=clock.now, sleep=clock.sleep)
        self.assertEqual(done, [])
        self.assertFalse(any(p.startswith('ros_1_leg_1_v_') for p in goals))
        self.assertTrue(bus.report['all_torque_off_verified'])

    def test_motor_snapshot_preserves_source_current_units_and_json_types(self):
        from dataclasses import asdict
        from leap_hand_control.recorded_runtime import motor_sample
        from sequence_flip_checked import signed_current
        state = self.make_state(1)
        state['current'][0] = 65535
        result = motor_sample(state, 1.)
        self.assertEqual(result.current_ma[0], signed_current(state['current'])[0])
        json.dumps(asdict(result), allow_nan=False)

    def runtime_bus_class(self):
        initial = self.make_state(0)
        initial['position'] = self.assets.grip.copy()
        initial['goal'] = self.assets.grip.copy()
        made = []
        class Bus(self.FakeBus):
            def __init__(bus, report, cancel):
                super().__init__(initial)
                bus.report, bus.cancel_callback = report, cancel
                bus.controlled = False
                bus.closed = False
                bus.packet = NS(ping=lambda port, motor: (1240, 0, 0))
                fake_sync_transport(bus, self.pose.FIELDS)
                report['port'] = 'VIRTUAL'
                made.append(bus)

            def read(bus, motor, address, size=1):
                return {10: 0, 11: 5, 20: 0, 6: 53, 8: 3, 38: 500}[address]
            def close(bus):
                bus.closed = True
        return Bus, made

    def test_source_runtime_preflight_is_read_only_then_request_stops_cleanly(self):
        from leap_hand_control.recorded_runtime import SourceRuntime
        from final_grip_single_instance_20261116 import SingleInstance
        Bus, made = self.runtime_bus_class()
        pending, stop, samples, completed = Queue(), Event(), [], []
        # Requested face is already up: prepare G without rotation.
        pending.put((1, (), {'target_face': 'U', 'face_direction_order': 'URFDLB'}))
        clock, original_loop = self.Clock(), self.pose.run_pose
        class TimedBus(Bus):
            def __init__(bus, *args):
                super().__init__(*args)
                tx = bus.packet.syncReadTx
                def timed_tx(*args):
                    clock.sleep(.04)
                    return tx(*args)
                bus.packet.syncReadTx = timed_tx

            def snapshot(bus):
                if bus.report.get('off_preload_confirmation', {}).get('accepted') is False:
                    clock.sleep(.123)
                return super().snapshot()

        Bus = TimedBus
        runtime = SourceRuntime(self.assets.root, expected_port='VIRTUAL')
        def ready(grip):
            self.assertEqual(made[0].writes, [])
            self.assertEqual(tuple(grip), tuple(self.assets.grip))
        def done(token):
            completed.append(token)
            self.assertTrue(np.all(made[0].state['torque']))
            stop.set()
        def loop(*args, **kwargs):
            return original_loop(*args, **kwargs, now=clock.now, sleep=clock.sleep)
        partial = self.assets.partial_recovery_controller()
        with patch.object(partial, 'RecoveryBus', Bus), \
                patch.object(self.pose, 'run_pose', loop), \
                patch('final_grip_single_instance_20261116.SingleInstance', return_value=contextlib.nullcontext()), \
                contextlib.redirect_stdout(io.StringIO()):
            runtime.run(stop, pending, samples.append, done, ready)
        self.assertEqual(completed, [1])
        preload = made[0].report['off_preload_confirmation']
        self.assertTrue(preload['accepted'])
        self.assertEqual(len(made[0].report['off_preload_snapshots']), 3)
        self.assertAlmostEqual(preload['elapsed_seconds'], .16)
        self.assertTrue(runtime.shutdown_confirmed)
        self.assertTrue(made[0].closed)
        self.assertTrue(samples)
        self.assertEqual(made[0].report['requested_commands'][0]['target_face'], 'U')
        self.assertEqual(sum(a == 64 and np.all(v) for a, v in made[0].writes), 1)

    def test_idle_read_deadline_recovery_requires_two_complete_samples(self):
        from leap_hand_control.recorded_runtime import SourceRuntime

        timeout_message = 'ID4 Sync READ comm=-3002'
        cases = (
            ('single_timeout', (2,), 4, ['sync']),
            ('timeout_after_one_clean_read', (2, 4), 6, ['sync', 'unicast']),
            ('repeated_timeout', (2, 3, 4, 5), 5, ['sync', 'unicast', 'unicast']),
            ('device_error', (2,), 3, ['sync']),
        )
        for case, timeout_reads, last_read, methods in cases:
            with self.subTest(case=case):
                fake_bus, made = self.runtime_bus_class()
                stop, samples, read_states = Event(), [], []

                class Bus(fake_bus):
                    def __init__(bus, *args):
                        super().__init__(*args)
                        bus.read_count = 0
                        bus._read_recovery_times = []

                    def snapshot(bus):
                        bus.read_count += 1
                        if bus.read_count in timeout_reads:
                            raise TimeoutError(timeout_message)
                        if bus.read_count == 3 and case == 'device_error':
                            raise RuntimeError('Motor device error')
                        if bus.read_count == last_read:
                            stop.set()
                        return super().snapshot()

                    def _unicast_full_health(bus):
                        try:
                            return sync_snapshot(bus, None), 0, 0, {}
                        except TimeoutError:
                            return None, -3002, 0, {}

                runtime = SourceRuntime(self.assets.root, expected_port='VIRTUAL')
                partial = self.assets.partial_recovery_controller()
                expected_error = {
                    'device_error': 'Motor device error',
                    'repeated_timeout': 'Idle READ recovery exhausted',
                }.get(case)

                def sync_snapshot(bus, _):
                    read_states.append(runtime.communication_status(None)['active'])
                    return Bus.snapshot(bus)

                with patch('leap_hand_control.recorded_runtime.full_sync_snapshot',
                           side_effect=sync_snapshot), \
                        patch('combined_quiet_reserve_20261029.quiet'), \
                        patch.object(partial, 'RecoveryBus', Bus), \
                        patch('final_grip_single_instance_20261116.SingleInstance',
                              return_value=contextlib.nullcontext()):
                    check = self.assertRaisesRegex(RuntimeError, expected_error) if expected_error else contextlib.nullcontext()
                    with check:
                        runtime.run(stop, Queue(), samples.append, lambda _: None, lambda _: None)
                bus = made[0]
                self.assertEqual(bus.read_count, last_read)
                self.assertEqual(read_states, [False] + [True] * (last_read - 2))
                self.assertEqual([e['method'] for e in bus.report['idle_read_fallback_attempts']],
                                 methods)
                self.assertEqual(len(samples), 1 if expected_error else 2)
                self.assertEqual(bus.writes, [])
                self.assertTrue(bus.closed)
                self.assertTrue(runtime.shutdown_confirmed)

    def test_startup_preflight_recovers_one_read_deadline_without_writes(self):
        from leap_hand_control.recorded_runtime import SourceRuntime

        fake_bus, made = self.runtime_bus_class()
        stop, samples, ready = Event(), [], []
        class Bus(fake_bus):
            def __init__(bus, *args):
                super().__init__(*args)
                bus.read_count = 0
                bus._read_recovery_times = []

            def snapshot(bus):
                bus.read_count += 1
                if bus.read_count == 1:
                    raise RuntimeError('Complete Sync READ exceeded shared200ms')
                if bus.read_count >= 5:
                    stop.set()
                return super().snapshot()

        runtime = SourceRuntime(self.assets.root, expected_port='VIRTUAL')
        partial = self.assets.partial_recovery_controller()
        with patch('leap_hand_control.recorded_runtime.full_sync_snapshot',
                   side_effect=lambda bus, _: Bus.snapshot(bus)), \
                patch('combined_quiet_reserve_20261029.quiet'), \
                patch.object(partial, 'RecoveryBus', Bus), \
                patch('final_grip_single_instance_20261116.SingleInstance',
                      return_value=contextlib.nullcontext()):
            runtime.run(stop, Queue(), samples.append, lambda _: None,
                        lambda grip: ready.append(tuple(grip)))
        self.assertTrue(ready)
        self.assertTrue(samples)
        self.assertTrue(made[0].report['idle_read_retries'])
        self.assertEqual(made[0].writes, [])
        self.assertTrue(made[0].closed)
        self.assertTrue(runtime.shutdown_confirmed)

    def test_source_runtime_port_mismatch_closes_without_any_write(self):
        from leap_hand_control.recorded_runtime import SourceRuntime
        Bus, made = self.runtime_bus_class()
        runtime = SourceRuntime(self.assets.root, expected_port='OTHER_PORT')
        partial = self.assets.partial_recovery_controller()
        with patch.object(partial, 'RecoveryBus', Bus), \
                patch('final_grip_single_instance_20261116.SingleInstance', return_value=contextlib.nullcontext()):
            with self.assertRaisesRegex(RuntimeError, 'port differs'):
                runtime.run(Event(), Queue(), lambda _: None, lambda _: None, lambda _: None)
        self.assertTrue(made[0].closed)
        self.assertEqual(made[0].writes, [])
        self.assertTrue(runtime.shutdown_confirmed)

    def test_tracking_pacing_does_not_change_targets(self):
        from leap_hand_control.recorded_runtime import CommandSequence

        sequence = CommandSequence(self.assets, self.pose, self.plan, None, None, {}, None)
        target = self.assets.grip.copy()
        sequence.rows_list = [target.copy()]
        sequence.bus = NS(last_reviewed_state={})
        for lead, period in ((0, .075), (39, .075), (40, .1125), (55, .1125), (56, .150)):
            with self.subTest(lead=lead):
                sequence.bus.last_reviewed_state['position'] = target.copy()
                sequence.bus.last_reviewed_state['position'][0] -= lead
                self.assertEqual(sequence.period(0, True), period)
                self.assertEqual(sequence.period(0, False), .075)
                np.testing.assert_array_equal(sequence.rows_list[0], target)
        self.assertEqual(sequence.report['tracking_pacing'],
                         dict(slowed_cycles=3, worst_predicted_ticks=56))



    def test_all_recorded_commands_use_same_goal_recovery_without_replaying_rows(self):
        from leap_hand_control.recorded_runtime import SourceRuntime
        import time
        partial = self.assets.partial_recovery_controller()
        initial = self.make_state(0)
        initial['position'] = self.assets.grip.copy()
        initial['goal'] = self.assets.grip.copy()
        runtime = SourceRuntime(self.assets.root, expected_port='VIRTUAL')
        native = partial.RecoveryBus
        made, goals, injected = [], [], set()
        recovered_writes = []
        fake = self.FakeBus

        class Bus(native):
            def __init__(bus, report, cancel):
                bus.__dict__.update(fake(initial).__dict__)
                bus.report, bus.cancel_callback = report, cancel
                bus.controlled = bus._motion_paused = bus._shutdown_started = False
                bus._using_unicast = bus.read_only = False
                bus.closed = False
                bus.packet = NS(ping=lambda port, motor:(1240, 0, 0))
                fake_sync_transport(bus, self.pose.FIELDS)
                report['port'] = 'VIRTUAL'
                made.append(bus)
                bus.host_silent = False
                def reopen():
                    bus.host_silent = False
                bus.port.ser = NS(port='VIRTUAL', baudrate=1000000, is_open=True,
                                  close=lambda:None, open=reopen)
                read = bus.packet.readRx
                bus.packet.readRx = lambda *a: ([], -3001, 0) if bus.host_silent else read(*a)

            def read(bus, motor, address, size=1):
                return {10:0, 11:5, 20:0, 6:53, 8:3, 38:500}[address]

            def snapshot(bus):
                phase = bus.report.get('phase', '')
                key = next((key for prefix, key in (
                    ('ros_entry_', 'entry'), ('ros_1_G_hold', 'G_hold'),
                    ('ros_2_h_', 'horizontal'), ('ros_3_v_', 'vertical'),
                    ('ros_4_leg_1_v_', 'face_route')) if phase.startswith(prefix)), None)
                if ('accepted_start_goal' in bus.report and np.any(bus.state['torque'])
                        and key is not None and key not in injected):
                    injected.add(key)
                    if key == 'vertical':
                        bus.host_silent = True
                    bus.inject_delay = True
                    bus._motion_operation()
                if key == 'G_hold' and key in injected and 'partial' not in injected:
                    injected.add('partial')
                    bus.state['torque'][0] = 0
                    bus.state['watchdog'][0] = 0
                    bus.state['watchdog'][1:] = 255
                    bus.state['current_cap'][0] = 2352
                    bus.state['position'][0] += 12
                    bus.state['goal'][0] = bus.state['position'][0]
                state = fake.snapshot(bus)
                bus._notice_partial(state)
                return state

            def _motion_operation(bus):
                if getattr(bus, 'inject_delay', False):
                    bus.inject_delay = False
                    raise RuntimeError('Complete Sync READ exceeded shared200ms')
                if bus.host_silent:
                    return None, -3001, 0, dict(first_incomplete_id=1, received_data_bytes=0)
                return fake.snapshot(bus), 0, 0, {}

            def verify_reset_config(bus, indices, start, command, deadline):
                np.testing.assert_array_equal(indices, [0])

            def recovery_write(bus, field, indices, values, deadline):
                if not len(indices):
                    return
                status = runtime.communication_status(time.monotonic())
                self.assertTrue(status['active'] and status['partial_torque_recovering'])
                self.assertAlmostEqual(status['deadline']-status['started_at'],
                                       bus.report['partial_torque_recovery']['return_budget_s'])
                if field == 'goal' and np.all(bus.state['torque'][indices]):
                    limit = bus.report['partial_torque_recovery']['return_step_limit_ticks']
                    self.assertLessEqual(np.max(abs(bus.state['goal'][indices]-values)), limit)
                    bus.state['position'][indices] = values
                bus.state[field][indices] = values
                recovered_writes.append((field, (indices+1).tolist(), values.tolist()))

            def write(bus, address, size, values):
                if bus._motion_paused:
                    raise AssertionError('Write occurred during READ-only recovery pause')
                if address == 116:
                    self.pose.validate_goal_return(values,bus.last_goal_command,bus.entry_anchor)
                    goals.append((bus.report.get('phase', ''), np.asarray(values).copy()))
                return fake.write(bus, address, size, values)

            def off(bus):
                return fake.off(bus)

            def close(bus):
                bus.closed = True

        pending, stop, done, samples = Queue(), Event(), [], []
        jobs = [(1, 'grip'), (2, 'horizontal'), (3, 'vertical'),
                (4, ('horizontal', 'vertical'), {'primitive_id':'orient_face_up_and_support'})]
        pending.put(jobs[0])

        def completed(token):
            done.append(token)
            if token < len(jobs):
                pending.put(jobs[token])
            else:
                stop.set()

        clock, original_loop = self.Clock(), self.pose.run_pose

        def loop(*args, **kwargs):
            return original_loop(*args, **kwargs, now=clock.now, sleep=clock.sleep)

        original_restore = partial.restore

        def restore(*args, **kwargs):
            start, virtual_start = time.perf_counter(), clock.now()
            return original_restore(*args, **kwargs,
                                    now=lambda: start + clock.now() - virtual_start,
                                    sleep=clock.sleep)

        adapter = NS(vid=0x0403, pid=0x6014, serial_number='FTBENPSAA', device='VIRTUAL')
        def quiet(bus, deadline, trace, **kwargs):
            trace['discarded_bytes'] = 0
        with patch.object(partial, 'RecoveryBus', Bus), patch.object(partial, 'restore', restore), \
                patch.object(self.pose, 'run_pose', loop), \
                patch('combined_quiet_reserve_20261029.quiet', side_effect=quiet), \
                patch('serial.tools.list_ports.comports', return_value=[adapter]), \
                patch('final_grip_single_instance_20261116.SingleInstance', return_value=contextlib.nullcontext()), \
                contextlib.redirect_stdout(io.StringIO()):
            runtime.run(stop, pending, samples.append, completed, lambda grip:None)
        self.assertEqual(done, [1, 2, 3, 4])
        self.assertEqual(injected, {'entry', 'G_hold', 'horizontal', 'vertical', 'face_route', 'partial'})
        events = made[0].report['communication_pause_events']
        self.assertEqual(len(events), 5)
        vertical = next(e for e in events if e['phase'].startswith('ros_3_v_'))
        self.assertEqual(vertical['host_reopen']['after_attempt'], 12)
        self.assertEqual(vertical['host_reopen']['status'], 'opened_awaiting_full_health')
        self.assertEqual(len(vertical['attempts']), 14)
        self.assertTrue(all([a['method'] for a in e['attempts'][-2:]] == ['full16_sync'] * 2 for e in events))
        self.assertTrue(all(e['status']=='resumed' and e['clean_reads']==2 for e in events))
        self.assertTrue(all(e['completed_goals_before']==e['completed_goals_after'] for e in events))
        event = made[0].report['partial_torque_recovery']
        self.assertEqual(event['status'], 'resumed')
        self.assertEqual(event['completed_goals_before'], event['completed_goals_after'])
        self.assertIn(('torque', [1], [1]), recovered_writes)
        self.assertIn(('watchdog', list(range(2,17)), [0]*15), recovered_writes)
        for prefix, kind in (('ros_2_h_', 'horizontal'), ('ros_3_v_', 'vertical'),
                             ('ros_4_leg_0_h_', 'horizontal'), ('ros_4_leg_1_v_', 'vertical')):
            actual = np.array([q for phase, q in goals if phase.startswith(prefix)])
            np.testing.assert_array_equal(actual, self.assets.goals[kind])
        self.assertTrue(runtime.shutdown_confirmed)
        self.assertTrue(made[0].closed)
        self.assertEqual(sum(a==64 and np.all(v) for a, v in made[0].writes), 1)
        self.assertTrue(all(s.acquired_at <= time.monotonic() for s in samples))



if __name__ == '__main__':
    unittest.main()
