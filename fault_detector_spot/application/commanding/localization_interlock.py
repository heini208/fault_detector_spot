"""Serialize command admission and landmark corrections within the runner."""

from threading import Lock
import time


class LocalizationInterlock:
    def __init__(self, execution_idle, clock=time.monotonic):
        self._idle = execution_idle
        self._clock = clock
        self._lock = Lock()
        self._generation = 0
        self._command = False
        self._correcting = False
        self._hold_until = 0.0
        self._closed = False

    def begin_command(self, *, cancel=False):
        with self._lock:
            if not cancel and (self._closed or self._command or self._correcting
                               or self._clock() < self._hold_until):
                return False
            self._generation += 1
            self._command = True
            return True

    def finish_command(self):
        with self._lock:
            self._command = False

    def close(self):
        with self._lock:
            self._closed = True

    def idle_generation(self):
        # Never call execution owners while holding the admission lock.
        with self._lock:
            generation = self._generation
            if self._closed or self._command or self._correcting:
                return None
        if not self._idle():
            return None
        with self._lock:
            if self._closed or self._generation != generation:
                return None
            return generation

    def correct(self, generation, publish, settle_sec):
        # Reject work computed across even a complete start/finish cycle.
        if generation is None or self.idle_generation() != generation:
            return False
        with self._lock:
            if (self._closed or generation != self._generation or self._command
                    or self._correcting or self._clock() < self._hold_until):
                return False
            self._correcting = True
            self._generation += 1
        try:
            publish()
        finally:
            # Publication may have reached DDS even if it raised. Cancellation
            # stays admissible throughout publication and the settling period.
            with self._lock:
                self._hold_until = self._clock() + settle_sec
                self._correcting = False
        return True
