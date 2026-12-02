"""Bounded READ wait visibility; never replace telemetry with fresh timestamps."""
from contextlib import contextmanager
from threading import RLock
import time


MAXIMUM_COMMUNICATION_WAIT_S = 10.2  # Original200ms plus the separate10s pause.


class CommunicationRecovery:
    def __init__(self):
        self.lock = RLock()
        self.pending_since = None
        self.pending_deadline = None
        self.partial_torque = False
        self.read_since = None
        self.guarded_read = False
        self.error = ''

    def reading(self, began, *, guarded=False):
        with self.lock:
            self.read_since = began
            self.guarded_read = guarded

    def read_finished(self):
        with self.lock:
            self.read_since = None

    def missing(self, began):
        with self.lock:
            if self.pending_since is None:
                self.pending_since = began
                self.pending_deadline = began+MAXIMUM_COMMUNICATION_WAIT_S

    def restoring(self, began, budget):
        with self.lock:
            if not self.partial_torque:
                self.pending_since = began
                self.pending_deadline = began+budget
                self.partial_torque = True
            else:
                self.pending_deadline = max(self.pending_deadline, self.pending_since+budget)

    def validated(self):
        with self.lock:
            self.pending_since = self.pending_deadline = None
            self.partial_torque = False

    def failed(self, error):
        with self.lock:
            self.error = str(error)

    def finish(self):
        with self.lock:
            self.validated()
            self.read_since = None

    def status(self, now):
        with self.lock:
            pending, reading = self.pending_since, self.read_since
            return dict(active=pending is not None,
                started_at=pending,
                deadline=self.pending_deadline,
                partial_torque_recovering=self.partial_torque,
                read_in_progress=reading is not None,
                guarded_read=reading is not None and self.guarded_read,
                read_started_at=reading,
                read_deadline=None if reading is None else reading+.2,
                error=self.error)


@contextmanager
def recovery_sampling(controller, tracker, validated, *, partial=None, reset_hold=None):
    """The one serial owner installs/restores the source sampler under its lock."""
    import calibrated_two_full_health_20261028 as calibrated
    import leap_measured_grip_hold_20261117 as pose
    original = calibrated.sample
    if original is not controller.FAST_SAMPLE:
        raise RuntimeError('Unexpected recorded sampler override; no motion.')
    original_resume = getattr(controller, 'resume_health', None)
    original_restore = partial.restore if partial is not None else None

    def resume(*args, **kwargs):
        # A complete-but-late read may have no failed packet. Explicitly mark
        # its bounded pause without replacing any telemetry timestamp.
        tracker.missing(time.monotonic())
        result = original_resume(*args, **kwargs)
        if args and getattr(args[0], 'resumed_on_sync', False):
            args[0]._using_unicast = False
        return result

    def sample(bus, command, report, phase, **kwargs):
        guarded = 'accepted_start_goal' in report
        if guarded:
            bus._first_guarded_read = True
            tracker.reading(time.monotonic(), guarded=True)
        try:
            sampler = partial.sample if partial is not None else controller.sample
            result = sampler(bus, command, report, phase, **kwargs)
            validated(bus, result[0])
            tracker.validated()
            return result
        except pose.OperatorStop:
            raise
        except BaseException as exc:
            tracker.failed(exc)
            raise
        finally:
            if guarded:
                bus._first_guarded_read = False
                tracker.read_finished()

    def restore(*args, **kwargs):
        began = time.monotonic()
        tracker.restoring(began, partial.RECOVERY_SECONDS)
        reset_hold()
        return original_restore(*args, **kwargs,
                                extend_deadline=lambda budget: tracker.restoring(began, budget))

    calibrated.sample = sample
    if original_resume is not None:
        controller.resume_health = resume
    if partial is not None:
        partial.restore = restore
    try:
        yield
    finally:
        calibrated.sample = original
        if original_resume is not None:
            controller.resume_health = original_resume
        if partial is not None:
            partial.restore = original_restore
