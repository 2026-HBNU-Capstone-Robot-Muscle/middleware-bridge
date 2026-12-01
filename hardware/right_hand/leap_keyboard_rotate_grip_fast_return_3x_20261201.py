"""A/B recovery trial with faster movement from completed rotation to G."""
import numpy as np

import leap_keyboard_rotate_grip_20261125 as keyboard
from leap_keyboard_rotate_grip_auto_recovery_20261201 import RecoveryKeyboard, recovery_entry
from rotation_speed_resume_plan_20261125 import SLOW_SEATING_PHASES
from vertical_speed_retime_20261125 import select_rows


def retime_horizontal_return(compiled):
    labels = np.asarray(compiled['labels'])
    dense = compiled['dense']
    indices = compiled['indices']
    slow = np.isin(labels, list(SLOW_SEATING_PHASES))
    if set(labels[slow]) != SLOW_SEATING_PHASES:
        raise RuntimeError('Missing original slow horizontal return phases')
    transitions = np.flatnonzero(np.diff(np.r_[False, slow, False]))
    keep = np.ones(len(indices), dtype=bool)
    for begin, end in zip(transitions[::2], transitions[1::2]):
        region = indices[begin:end]
        if begin == 0 or region[0] != indices[begin-1]+1 or np.any(np.diff(region) != 1):
            raise RuntimeError('Slow return must use consecutive dense source goals')
        _, _, offsets, _ = select_rows(dense[region[0]-1], dense[region], labels[begin:end], factor=3)
        keep[begin:end] = False
        keep[begin+offsets] = True
    return dict(rows=compiled['rows'][keep], dense=dense,
                indices=indices[keep], labels=labels[keep].tolist())


class FastReturnKeyboard(RecoveryKeyboard):
    def __init__(self, report):
        super().__init__(report)
        original = self.compiled['horizontal']
        self.compiled['horizontal'] = retime_horizontal_return(original)
        self.horizontal_return_goals = {
            'before': sum(p in SLOW_SEATING_PHASES for p in original['labels']),
            'after': sum(p in SLOW_SEATING_PHASES for p in self.compiled['horizontal']['labels']),
        }

    def _limit(self):
        if self.moving and self.labels[self.index] in SLOW_SEATING_PHASES:
            return 6
        return super()._limit()

    def metadata(self):
        return dict(super().metadata(), horizontal_return_speed_trial=True,
                    horizontal_return_retimed_goals=self.horizontal_return_goals,
                    horizontal_return_maximum_step_ticks=6,
                    horizontal_return_faster_phases=sorted(SLOW_SEATING_PHASES),
                    vertical_return_already_source_selected=True)

    def message(self, phase):
        message = super().message(phase)
        if phase in SLOW_SEATING_PHASES:
            message = message.replace('기존1배속/2틱. ', '')
            message = message.replace('마지막 받침/파지는 기존1배속으로 진행합니다. ', '')
            return '가로 회전 후 G 복귀 3배속 시험. ' + message
        return message


def main(argv=None):
    with recovery_entry():
        keyboard.KeyboardRotationSequence = FastReturnKeyboard
        return keyboard.main(argv)


if __name__ == '__main__':
    raise SystemExit(main())
