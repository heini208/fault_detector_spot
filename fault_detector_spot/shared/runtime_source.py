"""Common lifecycle contract for long-lived runtime state sources."""

from abc import ABC, abstractmethod
from threading import RLock


class RuntimeSource(ABC):
    """Own long-lived ROS state subscriptions used during operation."""

    @abstractmethod
    def destroy(self) -> None:
        """Destroy ROS resources owned by this source."""


class TimedStateSource(RuntimeSource):
    """Track freshness of one state stream using its local receipt time."""

    def __init__(self, node, stale_after_sec: float, monotonic_clock):
        self.node = node
        self.stale_after_sec = stale_after_sec
        self._monotonic_clock = monotonic_clock
        self._lock = RLock()
        self._last_received_at = None

    @property
    def last_received_at(self):
        with self._lock:
            return self._last_received_at

    def is_stale(self, now: float = None) -> bool:
        current = self._monotonic_clock() if now is None else float(now)
        with self._lock:
            received_at = self._last_received_at
        return not self._is_fresh(received_at, current)

    def _is_fresh(self, received_at, current: float) -> bool:
        if received_at is None:
            return False
        return current - received_at <= self.stale_after_sec


__all__ = ["RuntimeSource", "TimedStateSource"]
