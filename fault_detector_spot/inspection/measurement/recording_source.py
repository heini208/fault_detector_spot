"""Lifecycle and per-channel state shared by measurement recording sources."""

from abc import ABC, abstractmethod
from collections.abc import Callable
from threading import RLock

from fault_detector_spot.inspection.measurement.measurement_models import MeasurementRecording
from fault_detector_spot.inspection.measurement.measurement_repository import MeasurementRepository
from fault_detector_spot.inspection.model.sensor_models import SensorChannel


FirstSampleCallback = Callable[[str, int], None]
SourceErrorCallback = Callable[[str, Exception], None]


class RecordingSource(ABC):
    """Record a single channel, with error suppression local to that channel."""

    def __init__(
        self,
        node,
        repository: MeasurementRepository,
        recording: MeasurementRecording,
        channel: SensorChannel,
        on_first_sample: FirstSampleCallback | None,
        on_error: SourceErrorCallback | None,
    ):
        self._node = node
        self._repository = repository
        self._recording = recording
        self._channel = channel
        self._on_first_sample = on_first_sample
        self._on_error = on_error
        self._active = False
        self._first_sample_received = False
        self._last_error_text = None
        self._lock = RLock()

    @property
    def channel_id(self) -> str:
        """Return the stable configured channel ID."""
        return self._channel.channel_id

    @property
    def active(self) -> bool:
        """Return whether this source currently accepts samples."""
        with self._lock:
            return self._active

    @abstractmethod
    def start(self) -> None:
        """Start recording the configured channel."""

    @abstractmethod
    def stop(self) -> None:
        """Stop recording and release resources owned by this source."""

    def _notify_error(self, exception: Exception) -> None:
        error_callback = None
        with self._lock:
            error_text = f"{type(exception).__name__}: {exception}"
            if error_text != self._last_error_text:
                self._last_error_text = error_text
                error_callback = self._on_error
        if error_callback is not None:
            error_callback(self._channel.channel_id, exception)
