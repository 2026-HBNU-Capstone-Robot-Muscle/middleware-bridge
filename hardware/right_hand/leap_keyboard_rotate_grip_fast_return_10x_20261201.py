"""Local A/B trial with 3x initial grip entry and 10x horizontal grip return."""
from itertools import groupby

import numpy as np

import leap_keyboard_rotate_grip_20261125 as keyboard
from leap_keyboard_rotate_grip_auto_recovery_20261201 import recovery_entry
from leap_keyboard_rotate_grip_fast_entry_3x_20261201 import FastGripEntry
from leap_keyboard_rotate_grip_fast_return_3x_20261201 import FastReturnKeyboard
from rotation_speed_resume_plan_20261125 import SLOW_SEATING_PHASES
from vertical_speed_retime_20261125 import select_rows


FACTOR = 10
MAX_GRIP_STEP = 2 * FACTOR
VERTICAL_MIDDLE_PHASE = 'trial_vertical_direct_return_final_taught_1'


def select_grip_rows(start, rows, phase):
    # Use the existing rules for phase endpoints, motion reversals and holds.
    _, _, _, mandatory = select_rows(start, rows, [phase] * len(rows))
    chosen = [int(mandatory[0])]
    for boundary in mandatory[1:]:
        while chosen[-1] < boundary:
            left = chosen[-1]
            right = min(left + FACTOR, int(boundary))
            while right > left + 1:
                fractions = np.linspace(0., 1., right-left+1)[:, None]
                line = rows[left] + fractions * (rows[right] - rows[left])
                if np.max(abs(rows[left:right+1] - line)) <= 1. + 1e-9:
                    break
                right -= 1
            chosen.append(right)
    return np.asarray(chosen)


def compact_vertical_middle(compiled):
    labels = np.asarray(compiled['labels'])
    band = np.flatnonzero(labels == VERTICAL_MIDDLE_PHASE)
    if not len(band) or np.any(np.diff(band) != 1):
        raise RuntimeError('Expected one continuous first vertical middle stage')
    first, last = int(band[0]), int(band[-1])
    indices, dense = compiled['indices'], compiled['dense']
    begin, end = int(indices[first]), int(indices[last])+1
    start = dense[begin-1]
    region = dense[begin:end]
    if np.any(region[:, :8] != start[:8]) or np.any(region[:, 12:] != start[12:]):
        raise RuntimeError('First vertical middle stage must leave the other fingers fixed')

    # This interpolation generates short repeats when a sub-tick command is
    # rounded. Preserve longer dwells and the exact start/end of the stage.
    repeat = np.all(np.diff(np.vstack([start, region]), axis=0) == 0, axis=1)
    keep = np.ones(len(region), dtype=bool)
    for repeated, group in groupby(enumerate(repeat), key=lambda entry: entry[1]):
        if repeated:
            run = [i for i, _ in group]
            if len(run) <= 2:
                keep[run] = False
    keep[[0, -1]] = True
    compact = np.flatnonzero(keep)
    _, _, offsets, _ = select_rows(start, region[compact], [VERTICAL_MIDDLE_PHASE]*len(compact))
    selected = begin + compact[offsets]
    updated = np.r_[indices[:first], selected, indices[last+1:]]
    return (dict(rows=dense[updated], dense=dense, indices=updated,
                 labels=[*compiled['labels'][:first], *([VERTICAL_MIDDLE_PHASE]*len(selected)),
                         *compiled['labels'][last+1:]]),
            {'before': len(band), 'after': len(selected)})


def retime_horizontal_grip(compiled):
    dense = compiled['dense']
    indices = compiled['indices']
    updated, labels = [], []
    for phase, group in groupby(enumerate(compiled['labels']), key=lambda entry: entry[1]):
        active = indices[[index for index, _ in group]]
        if phase in SLOW_SEATING_PHASES:
            first, last = int(active[0]), int(active[-1])
            active = first + select_grip_rows(dense[first-1], dense[first:last+1], phase)
        updated.extend(active.tolist())
        labels.extend([phase] * len(active))
    return dict(rows=dense[updated], dense=dense, indices=np.asarray(updated), labels=labels)


class FastReturn10x(FastGripEntry, FastReturnKeyboard):
    def __init__(self, report):
        super().__init__(report)
        horizontal = retime_horizontal_grip(self.compiled['horizontal'])
        self.compiled['horizontal'] = horizontal
        self.horizontal_return_goals = {
            '1x': self.horizontal_return_goals['before'],
            '3x': self.horizontal_return_goals['after'],
            '10x': sum(phase in SLOW_SEATING_PHASES for phase in horizontal['labels']),
        }
        vertical, self.vertical_middle_goals = compact_vertical_middle(self.compiled['vertical'])
        self.compiled['vertical'] = vertical

    def _limit(self):
        if self.moving and self.labels[self.index] in SLOW_SEATING_PHASES:
            return MAX_GRIP_STEP
        return super()._limit()

    def metadata(self):
        return dict(super().metadata(), maximum_step_ticks=MAX_GRIP_STEP,
                    horizontal_return_requested_speed_factor=FACTOR,
                    horizontal_return_maximum_step_ticks=MAX_GRIP_STEP,
                    vertical_first_middle_goals=self.vertical_middle_goals)

    def message(self, phase):
        message = super().message(phase)
        if phase in SLOW_SEATING_PHASES:
            return message.replace('가로 회전 후 G 복귀 3배속 시험.', '가로 회전 후 G 복귀 10배속 시험.')
        if phase == VERTICAL_MIDDLE_PHASE:
            return '세로 복귀. 검지를 유지하고 중지만 빠르게 옮깁니다. SPACE/Q/Esc: 중단/OFF.'
        return message


def main(argv=None):
    with recovery_entry():
        keyboard.KeyboardRotationSequence = FastReturn10x
        return keyboard.main(argv)


if __name__ == '__main__':
    raise SystemExit(main())
