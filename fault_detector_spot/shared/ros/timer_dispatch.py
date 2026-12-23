"""Fence queued timer callbacks during coordinated shutdown."""

from threading import Lock


class TimerDispatch:
    """Fence queued timer callbacks and retain already-running tick ownership."""

    def __init__(self, tick):
        self._tick = tick
        self._lock = Lock()
        self._paused = False
        self._active = 0

    def tick(self):
        with self._lock:
            if self._paused:
                return
            self._active += 1
        try:
            return self._tick()
        finally:
            with self._lock:
                self._active -= 1

    def pause(self):
        with self._lock:
            self._paused = True

    def status(self):
        with self._lock:
            return self._active == 0, f"{self._active} timer callbacks awaiting completion"
