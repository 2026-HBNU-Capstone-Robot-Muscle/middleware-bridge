"""A/B partial recovery trial with faster movement into the initial G pose."""
import numpy as np

import leap_keyboard_rotate_grip_20261125 as keyboard
from leap_keyboard_rotate_grip_auto_recovery_20261201 import RecoveryKeyboard, recovery_entry
from vertical_speed_retime_20261125 import select_rows


FAST_ENTRY_PHASES = {
    'direct_entry_thumb_lower',
    'direct_entry_tips',
    'direct_entry_support',
}


def select_initial_grip_rows(start, dense, labels):
    # The existing selector pins every direct_entry_ phase. Expose only the
    # three grip moves to selection, and keep their true phase names.
    selectable = [f'fast_{label}' if label in FAST_ENTRY_PHASES else label for label in labels]
    selected, _, indices, _ = select_rows(start, dense, selectable, factor=3)
    return selected, np.asarray(labels)[indices].tolist(), indices


class FastGripEntry(RecoveryKeyboard):
    def rows(self, current):
        super().rows(current)
        dense = np.asarray(self.original_rows)
        selected, labels, indices = select_initial_grip_rows(self.entry, dense, self.labels)
        self.actual_rows = list(selected)
        self.indices = indices.tolist()
        self.labels = labels
        self.legs = ['entry'] * len(indices)
        self.report.update(initial_G_dense_goals=len(dense), initial_G_selected_goals=len(indices))
        return self.actual_rows

    def _limit(self):
        if self.moving and self.labels[self.index] in FAST_ENTRY_PHASES:
            return 6
        return super()._limit()

    def metadata(self):
        return dict(super().metadata(), fast_initial_G_entry=True,
                    entry_maximum_step_ticks=6,
                    entry_unaccelerated_maximum_step_ticks=2,
                    initial_G_dense_goals=self.report['initial_G_dense_goals'],
                    initial_G_selected_goals=self.report['initial_G_selected_goals'],
                    initial_G_accelerated_phases=sorted(FAST_ENTRY_PHASES),
                    initial_G_fast_phase_maximum_step_ticks=6)

    def message(self, phase):
        if phase in FAST_ENTRY_PHASES:
            descriptions = {
                'direct_entry_thumb_lower': '엄지를 먼저 내립니다.',
                'direct_entry_tips': '손가락 끝마디를 파지 모양으로 맞춥니다.',
                'direct_entry_support': '나머지 관절을 확정 파지에 맞춥니다.',
            }
            return 'G 진입 3배속 시험. ' + descriptions[phase] + ' SPACE/Q/Esc: 중단/OFF.'
        return super().message(phase)


def main(argv=None):
    with recovery_entry():
        keyboard.KeyboardRotationSequence = FastGripEntry
        return keyboard.main(argv)


if __name__ == '__main__':
    raise SystemExit(main())
