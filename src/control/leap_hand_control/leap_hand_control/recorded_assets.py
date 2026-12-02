"""Read-only, pinned source contract for the existing right-hand controller."""
import hashlib
import importlib
import importlib.util
import json
from pathlib import Path
import sys
from functools import lru_cache
from tempfile import TemporaryDirectory

import numpy as np
from leap_hand_control.recorded_orientation import FACE_UP_PRIMITIVE

MANIFEST_PATH = 'right_hand_rotation_20261125/middleware_speed_rotation/manifest.json'
MANIFEST_SHA256 = '97b6fb84828812ad707ec51071e57a3b02706252afe73ced75357dd748b24bd3'
SOURCE_COMMIT = '8a83325ae12fba51cd11a0ee2f4314203682b6d8'
RECOVERY_SOURCE_HASHES = {
    'grip_transport_recovery_20261125.py': '208e5f378d12f7416550d14fdbdfbec927833fb8865a8c8eeec0b8ea0e3f7871',
    'serial_error_observer_20261125.py': '94d87dc9747b261c6f45584276b9030409ba8d52dab8fc6918256910646f18c1',
    'grip_pause_resume_20261125.py': 'a1d445cc8457cb0a324215c2b852f7b7984fa97069a6ff3583542885213c3dfa',
    'grip_pause_resume_10s_trial_20261125.py': '93433e0bfadc5f147721d3e943a7b9e3457d071475d853dca4be0df8248b9e02',
    'leap_keyboard_rotate_grip_20261125.py': '178972a49d8589bbca6d533c295558a712a804515efd54433d897605d652b065',
    'leap_keyboard_rotate_grip_auto_recovery_20261201.py': 'de1414ce739344dc17c4b021c7502f65d9ca69a846ee951ad591c63ae14924b1',
    'leap_keyboard_rotate_grip_fast_return_3x_20261201.py': '2f5d1bcd8460c5546b4d206e789bfb6cceb24ba291f9c4eb42bc547e0da61468',
}
TRIAL_SOURCE_HASHES = {
    'leap_keyboard_rotate_grip_fast_return_10x_20261201.py': 'e965c5af7154f990fc1815ec51213a0bb23bcd618db801258095de8a05600562',
    'leap_keyboard_rotate_grip_fast_entry_3x_20261201.py': '053510d1f0f491b5d0f184a0b4f06dcc4de5f9a947d94e06663aa943298f58d2',
}
EMBEDDED_MARKER = 'middleware_embedded_source.txt'
EMBEDDED_RUNTIME_HASHES = {
    'build_taught_palm_transfer_20261118.py': '7241df95e11164bf2ceb2ac424127a0b1380ea6020b5766eb902838e5f79bf48',
    'grasp_place_plan.py': '3a61874d544792049ec5fe73ab9c46937ecb83e40744d0acf2fbbc2e44ba1db2',
    'grasp_recovery_plan.py': '7b7a066eaa836733c2aab34a2e57b4e91ee3f8f0a2e811b093133ea8798e80ea',
    'measured_grip_small_cycle_plan_20261117.py': 'b26721f6f80b3951efdbf35d42b128a68d1d5d36661ea9c7b336028220350d8c',
    'right_hand_rotation_20261117/user_measured_grip/pose_runner_manifest.json': '5f82ebfd28a6e4ff7b55df4e77777437a4e56eb379d136aa3d65d0c6e158703a',
    'right_hand_rotation_20261124/two_axis_cycle/candidate.npz': '8ec76bc66f353aeed6014e09ac59480becd04753f6e047ee80715a61d5ff2ff2',
    'right_hand_rotation_20261124/two_axis_cycle/operator_trial_manifest.json': 'a4f3c93ca9c606e3874203dabc61c0e9b3e3cc61ff4bcca52d5e4d3543f1498e',
}
LEGACY_IMPORT_HASHES = {
    'leap_hw': 'bcac41f9ab95a406c3ad571a84c7bdb4a98ff44f420759f204b266b627c452eb',
    'limits': '4852b466d90023519fc941622ae31e20457bad8518dbb201abb934232d685299',
}
PRIMITIVES = {
    'prepare_grip_and_support': 'grip',
    'rotate_horizontal_and_support': 'horizontal',
    'rotate_vertical_and_support': 'vertical',
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def exact_embedded_bytes(source, name, expected):
    path = (source/name).resolve(strict=True)
    path.relative_to(source)
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() == expected:
        return data
    if path.suffix in ('.py', '.json', '.md', '.txt', '.cmd'):
        lf = data.replace(b'\r\n', b'\n')
        for variant in (lf, lf.replace(b'\n', b'\r\n')):
            if hashlib.sha256(variant).hexdigest() == expected:
                return variant
    raise ValueError('Embedded recorded source hash mismatch: '+name)


@lru_cache(maxsize=None)
def stage_embedded_source(source):
    # Keep the verified tree for the process that imported its controller.
    manifest_data = exact_embedded_bytes(source, MANIFEST_PATH, MANIFEST_SHA256)
    manifest = json.loads(manifest_data)
    hashes = dict(manifest['source_hashes'], **RECOVERY_SOURCE_HASHES)
    hashes.update(TRIAL_SOURCE_HASHES)
    hashes.update(EMBEDDED_RUNTIME_HASHES)
    candidate = str(Path(MANIFEST_PATH).with_name('candidate.npz').as_posix())
    hashes.update({MANIFEST_PATH: MANIFEST_SHA256, candidate: manifest['candidate_sha256']})
    work = TemporaryDirectory(prefix='leap-ros-')
    try:
        for name, expected in hashes.items():
            data = exact_embedded_bytes(source, name, expected)
            destination = Path(work.name)/name
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(data)
    except BaseException:
        work.cleanup()
        raise
    return work


class RecordedAssets:
    """Validate every bound file before importing any external controller code."""

    def __init__(self, source_root, *, fast_grip_trial=False):
        self.fast_grip_trial = fast_grip_trial
        self.lock_root = Path(source_root).resolve(strict=True)
        self.root = self.lock_root
        if (self.lock_root/EMBEDDED_MARKER).is_file():
            self.root = Path(stage_embedded_source(self.lock_root).name)
        for name, expected in LEGACY_IMPORT_HASHES.items():
            if sha(Path(__file__).parent/'recorded_compat'/(name+'.py')) != expected:
                raise ValueError('Historical import hash mismatch: '+name)
        manifest_path = self.root / MANIFEST_PATH
        if sha(manifest_path) != MANIFEST_SHA256:
            raise ValueError('Recorded manifest differs from the pinned current11/25 source version.')
        self.manifest = json.loads(manifest_path.read_bytes())
        for name, expected in self.manifest['source_hashes'].items():
            path = (self.root / name).resolve(strict=True)
            path.relative_to(self.root)
            if sha(path) != expected:
                raise ValueError('Recorded source hash mismatch: ' + name)
        for name, expected in RECOVERY_SOURCE_HASHES.items():
            if sha(self.root/name) != expected:
                raise ValueError('Recorded communication recovery source hash mismatch: '+name)
        if fast_grip_trial:
            for name, expected in TRIAL_SOURCE_HASHES.items():
                if sha(self.root/name) != expected:
                    raise ValueError('Fast grip trial source hash mismatch: '+name)
        path = manifest_path.parent / 'candidate.npz'
        if sha(path) != self.manifest['candidate_sha256']:
            raise ValueError('Recorded candidate hash mismatch.')
        with np.load(path, allow_pickle=False) as data:
            self.grip = data['start'].copy()
            goals, phases = data['goals'].copy(), data['phases'].copy()
            dense, dense_phases = data['dense_goals'].copy(), data['dense_phases'].copy()
            indices, limits = data['source_indices'].copy(), data['step_limits'].copy()
        h = self.manifest['horizontal_goals']
        dh = self.manifest['horizontal_dense_goals']
        self.goals = {'grip': np.empty((0, 16), dtype=int),
                      'horizontal': goals[:h], 'vertical': goals[h:]}
        self.phases = {'grip': [], 'horizontal': phases[:h], 'vertical': phases[h:]}
        self.dense_goals = {'grip':np.empty((0,16),dtype=int),
                            'horizontal':dense[:dh], 'vertical':dense[dh:]}
        self.source_indices = {'grip':np.empty(0,dtype=int),
                               'horizontal':indices[:h], 'vertical':indices[h:]-dh}
        self.step_limits = {'grip':np.empty(0,dtype=int),
                            'horizontal':limits[:h], 'vertical':limits[h:]}
        if (self.grip.shape != (16,) or goals.shape != (h+self.manifest['vertical_goals'], 16)
                or not np.isfinite(goals).all() or np.any(goals != np.rint(goals))
                or any(not np.array_equal(rows[-1], self.grip)
                       for rows in (self.goals['horizontal'], self.goals['vertical']))):
            raise ValueError('Recorded paths must return to the same exact G.')
        if (dense.shape != (dh+self.manifest['vertical_dense_goals'],16)
                or phases.shape != (len(goals),) or dense_phases.shape != (len(dense),)
                or indices.shape != (len(goals),) or indices.dtype.kind not in 'iu'
                or np.any(indices<0) or np.any(indices>=len(dense)) or np.any(np.diff(indices)<=0)
                or limits.shape != (len(goals),) or not np.isin(limits,[2,6]).all()
                or not np.isfinite(dense).all() or np.any(dense!=np.rint(dense))
                or not np.array_equal(goals,dense[indices])
                or not np.array_equal(phases,dense_phases[indices])
                or np.max(abs(np.diff(np.vstack([self.grip,dense]),axis=0)))>2
                or np.any(np.max(abs(np.diff(np.vstack([self.grip,goals]),axis=0)),axis=1)>limits)):
            raise ValueError('Recorded speed source proof/step limits mismatch.')
        for kind in ('horizontal','vertical'):
            proof=self.source_indices[kind]
            if proof[0]!=0 or proof[-1]!=len(self.dense_goals[kind])-1:
                raise ValueError('Recorded speed path omits its source endpoints.')
        self._retime_horizontal()
        if self.fast_grip_trial:
            self._retime_vertical_trial()
            self._compact_grip_return('horizontal')
            self._compact_grip_return('vertical')
            self._lead_vertical_thumb(dense_phases[dh:])

    def _retime_horizontal(self):
        self.import_controller()
        runner = importlib.import_module('leap_keyboard_rotate_grip_fast_return_3x_20261201')
        revised = runner.retime_horizontal_return(self._compiled('horizontal'))
        maximum = 6
        if self.fast_grip_trial:
            trial = importlib.import_module('leap_keyboard_rotate_grip_fast_return_10x_20261201')
            revised = trial.retime_horizontal_grip(revised)
            maximum = trial.MAX_GRIP_STEP
        self._apply_selection('horizontal', revised, runner.SLOW_SEATING_PHASES, maximum)

    def _retime_vertical_trial(self):
        trial = importlib.import_module('leap_keyboard_rotate_grip_fast_return_10x_20261201')
        revised, _ = trial.compact_vertical_middle(self._compiled('vertical'))
        self._apply_selection('vertical', revised, {trial.VERTICAL_MIDDLE_PHASE}, 6)

    def _compiled(self, kind):
        prefix = kind[0]+'_'
        return dict(rows=self.goals[kind], dense=self.dense_goals[kind],
                    indices=self.source_indices[kind],
                    labels=[f'trial_{kind}_'+str(p).removeprefix(prefix) for p in self.phases[kind]])

    def _lead_vertical_thumb(self, dense_phases):
        from vertical_speed_retime_20261125 import select_rows

        # Two identical, torque-OFF readings, 2026-12-02 at 15:36:20 KST.
        taught_thumb = np.array([2715, 3149, 3193, 2611])
        approach = np.flatnonzero(dense_phases == 'v_direct_forward_index_middle_to_pitch_start')
        lower = np.flatnonzero(dense_phases == 'v_direct_forward_pitch_thumb_lower_first')
        source = self.source_indices['vertical']
        dense = self.dense_goals['vertical'].copy()
        begin = int(approach[0])
        start = dense[begin-1].copy()
        count = (int(np.max(abs(taught_thumb - start[:4]))) + 1) // 2
        lead = np.repeat(start[None, :], count + 6, axis=0)
        lead[:count, :4] = np.rint(np.linspace(start[:4], taught_thumb, count+1)[1:])
        lead[count:, :4] = taught_thumb
        dense[approach, :4] = taught_thumb
        _, _, approach_selection, _ = select_rows(
            lead[-1], dense[approach], dense_phases[approach], factor=2)
        # Match the original thumb endpoint without backtracking to the old
        # starting pose once the index and middle fingers are in place.
        dense[lower, :4] = np.rint(np.linspace(taught_thumb, dense[lower[-1], :4],
                                                len(lower)+1)[1:])
        dense = np.concatenate((dense[:begin], lead, dense[begin:]))
        dense_labels = np.concatenate((dense_phases[:begin],
            np.repeat('v_direct_forward_taught_thumb_lead', len(lead)), dense_phases[begin:]))
        insert = np.searchsorted(source, begin)
        resume = np.searchsorted(source, approach[-1]+1)
        # Pick every third original 2-tick sample while moving, then keep all
        # six samples at the taught pose for settling.
        selected_lead = np.r_[np.arange(0, count-1, 3), np.arange(count-1, len(lead))]
        indices = np.r_[source[:insert], begin+selected_lead,
                        approach[approach_selection]+len(lead), source[resume:]+len(lead)]
        old_limits = self.step_limits['vertical']
        limits = np.r_[old_limits[:insert], np.full(len(selected_lead), 6),
                       np.full(len(approach_selection), 4), old_limits[resume:]]
        goals = dense[indices]
        if (np.max(abs(np.diff(np.vstack([self.grip, dense]), axis=0))) > 2
                or np.any(np.max(abs(np.diff(np.vstack([self.grip, goals]), axis=0)), axis=1) > limits)):
            raise ValueError('Taught thumb sequence exceeds the checked vertical step limits.')
        _, plan = self.import_controller()
        plan.TwoAxisCycle().check_rows(self.grip, dense, plan.ORIGINAL_BOUNDS)
        self.dense_goals['vertical'] = dense
        self.source_indices['vertical'] = indices
        self.step_limits['vertical'] = limits
        self.goals['vertical'] = goals
        self.phases['vertical'] = dense_labels[indices]
        self.vertical_taught_thumb = taught_thumb.tolist()

    def _compact_grip_return(self, kind):
        phases = self.phases[kind]
        source = self.source_indices[kind]
        dense = self.dense_goals[kind]
        goals = self.goals[kind]
        keep = np.ones(len(source), dtype=bool)
        faster_phases = set()
        hold = ('h_return_fixed_grip_hold' if kind == 'horizontal'
                else 'v_direct_forward_pitch_source_stage_11_loaded_new_pose_hold')
        hold_rows = np.flatnonzero(phases == hold)
        if len(hold_rows) > 24 and np.all(goals[hold_rows] == goals[hold_rows[0]-1]):
            keep[hold_rows[23:-1]] = False  # Keep 24 samples, including the source endpoint.

        if kind == 'horizontal':
            repeat = np.all(goals[1:-1] == goals[:-2], axis=1)
            ends_repeat = np.any(goals[1:-1] != goals[2:], axis=1)
            begins_repeat = np.r_[True, np.any(goals[1:-2] != goals[:-3], axis=1)]
            close = np.isin(phases[1:-1], ('h_return_fixed_grip_close_index_lead',
                                          'h_return_fixed_grip_close'))
            interior = (phases[1:-1] == phases[:-2]) & (phases[1:-1] == phases[2:])
            keep[1:-1] &= ~(close & interior & repeat & begins_repeat & ends_repeat)
        else:
            for phase in ('v_direct_return_lower_index_middle_receiving',
                          'v_direct_return_thumb_lower_before_support',
                          'v_direct_return_final_taught_1_index_lead',
                          'v_direct_return_final_taught_1'):
                band = np.flatnonzero(phases == phase)
                if not len(band) or np.any(np.diff(band) != 1):
                    raise ValueError('Expected one continuous vertical return phase: ' + phase)
                for middle in band[1:-1:2]:
                    left, right = source[middle-1], source[middle+1]
                    region = dense[left:right+1]
                    delta = region[-1] - region[0]
                    if np.max(abs(delta)) > 12 or np.any(np.all(
                            np.diff(goals[middle-1:middle+2], axis=0) == 0, axis=1)):
                        continue
                    # Preserve joint reversals and follow the original path to within one tick.
                    steps = np.diff(region, axis=0)
                    if (np.any((steps != 0) & (np.sign(steps) != np.sign(delta)))
                            or np.max(abs(region - (region[0] + np.linspace(
                                0., 1., len(region))[:, None] * delta))) > 1. + 1e-9):
                        continue
                    keep[middle] = False
                faster_phases.add('trial_vertical_' + phase.removeprefix('v_'))

        selected = source[keep]
        compiled = self._compiled(kind)
        revised = dict(rows=dense[selected], indices=selected,
                       labels=np.asarray(compiled['labels'])[keep])
        self._apply_selection(kind, revised, faster_phases, 12)

    def _apply_selection(self, kind, revised, phases, maximum):
        source = self.source_indices[kind]
        selected = revised['indices']
        limits = self.step_limits[kind][np.searchsorted(source, selected)].copy()
        limits[np.isin(revised['labels'], list(phases))] = maximum
        if np.any(np.max(abs(np.diff(np.vstack([self.grip, revised['rows']]), axis=0)),
                         axis=1) > limits):
            raise ValueError(f'{kind} return exceeds the selected step limits.')
        self.goals[kind] = revised['rows']
        self.phases[kind] = np.asarray([kind[0]+'_'+p.removeprefix(f'trial_{kind}_')
                                        for p in revised['labels']])
        self.source_indices[kind] = selected
        self.step_limits[kind] = limits

    def import_controller(self):
        # Prevent an already imported copy from redirecting ROOT-bound assets.
        for name in ('leap_measured_grip_hold_20261117', 'two_axis_cycle_plan_20261124',
                     'vertical_speed_trial_plan_20261125', 'rotation_speed_resume_plan_20261125',
                     *(Path(name).stem for name in (*RECOVERY_SOURCE_HASHES, *TRIAL_SOURCE_HASHES))):
            loaded = sys.modules.get(name)
            if loaded is not None and Path(loaded.__file__).resolve().parent != self.root:
                raise RuntimeError('Another recorded source tree is already imported; restart the node.')
        root = str(self.root)
        if root not in sys.path:
            sys.path.insert(0, root)
        # Historical source imports refer to ../work/Leap_Test/deploy, which is
        # outside the shared package. Preserve those exact two import helpers;
        # the actual motor backend remains the checked source PoseBus.
        for name, expected in LEGACY_IMPORT_HASHES.items():
            loaded = sys.modules.get(name)
            if loaded is not None:
                if sha(Path(loaded.__file__)) != expected:
                    raise RuntimeError('Conflicting historical import: '+name)
                continue
            path = Path(__file__).parent/'recorded_compat'/(name+'.py')
            if sha(path) != expected:
                raise ValueError('Historical import hash mismatch: '+name)
            spec = importlib.util.spec_from_file_location(name, path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[name] = module
            try:
                spec.loader.exec_module(module)
            except BaseException:
                sys.modules.pop(name, None)
                raise
        pose = importlib.import_module('leap_measured_grip_hold_20261117')
        plan = importlib.import_module('two_axis_cycle_plan_20261124')
        pose.validate_sources()
        return pose, plan

    def recovery_controller(self):
        self.import_controller()
        return importlib.import_module('grip_pause_resume_10s_trial_20261125')

    def partial_recovery_controller(self):
        self.import_controller()
        return importlib.import_module('leap_keyboard_rotate_grip_auto_recovery_20261201')

    def speed_controller(self):
        self.import_controller()
        return importlib.import_module('vertical_speed_trial_plan_20261125')

    def summary(self):
        return dict(source_commit=SOURCE_COMMIT, source_root=str(self.lock_root),
                    source_hashes_verified=len(self.manifest['source_hashes']),
                    candidate_sha256=self.manifest['candidate_sha256'],
                    primitive_ids=[*PRIMITIVES, FACE_UP_PRIMITIVE], devices_opened=False,
                    historical_import_hashes_verified=len(LEGACY_IMPORT_HASHES),
                    communication_recovery_sources_verified=len(RECOVERY_SOURCE_HASHES),
                    communication_recovery_maximum_extra_pause_s=10.,
                    partial_torque_recovery_enabled=True,
                    horizontal_fast_return_goals=len(self.goals['horizontal']),
                    vertical_return_goals=len(self.goals['vertical']),
                    fast_grip_trial=self.fast_grip_trial,
                    vertical_pitch_approach_step_limit_ticks=4 if self.fast_grip_trial else 6,
                    vertical_taught_thumb_ticks=getattr(self, 'vertical_taught_thumb', None),
                    vertical_taught_thumb_step_limit_ticks=6 if self.fast_grip_trial else None,
                    index_then_middle_per_final_stage=True,
                    maximum_motion_step_ticks=20 if self.fast_grip_trial else 6,
                    entry_maximum_step_ticks=6 if self.fast_grip_trial else 2,
                    dense_source_proof_maximum_step_ticks=2,
                    arbitrary_face_orientation_mapping_available=True,
                    direction_mapping_basis='user_color_observations_20261124',
                    actual_ROS_direction_routing_tested=False)
