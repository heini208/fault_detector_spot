"""Surface-distance samples, stability checks, and bounded correction."""

from dataclasses import dataclass

import numpy as np

from fault_detector_spot.inspection.geometry.surface_plane import (
    SurfacePlane,
)
from fault_detector_spot.inspection.setup.reference_view_depth_projection import (
    ImageRegion,
)
from fault_detector_spot.inspection.sensing.surface_distance_validation import (
    require_positive_finite_distance,
)


@dataclass(frozen=True)
class SurfaceDistanceSample:
    """One quality-checked probe-tip distance sample."""

    distance_m: float
    stamp_seconds: float
    frame_id: str
    sample_count: int
    valid_pixel_ratio: float
    spread_m: float
    source_region: ImageRegion
    surface_plane_probe: SurfacePlane = None


@dataclass(frozen=True)
class SurfaceDistanceCorrection:
    """One bounded correction along the probe's local X axis."""

    measured_distance_m: float
    target_distance_m: float
    error_m: float
    inward_correction_m: float


@dataclass(frozen=True)
class SurfaceDistanceAggregate:
    """Stable multi-frame distance used for one supervised decision."""

    distance_m: float
    frame_id: str
    sample_count: int
    sample_span_sec: float
    peak_to_peak_m: float
    verified: bool
    correction: SurfaceDistanceCorrection
    surface_plane_probe: SurfacePlane = None


def bounded_surface_distance_correction(
    measured_distance_m: float,
    target_distance_m: float,
    maximum_step_m: float,
    tolerance_m: float = 0.005,
) -> SurfaceDistanceCorrection:
    """Return one finite inward correction, positive toward the surface."""
    for label, value in (
        ("Measured surface distance", measured_distance_m),
        ("Target surface distance", target_distance_m),
        ("Maximum correction step", maximum_step_m),
        ("Surface-distance tolerance", tolerance_m),
    ):
        require_positive_finite_distance(value, label)
    error_m = measured_distance_m - target_distance_m
    if abs(error_m) <= tolerance_m:
        inward_correction_m = 0.0
    else:
        inward_correction_m = max(
            -maximum_step_m,
            min(maximum_step_m, error_m),
        )
    return SurfaceDistanceCorrection(
        measured_distance_m=float(measured_distance_m),
        target_distance_m=float(target_distance_m),
        error_m=float(error_m),
        inward_correction_m=float(inward_correction_m),
    )


def aggregate_surface_distance_samples(
    samples,
    target_distance_m: float,
    maximum_step_m: float,
    tolerance_m: float = 0.005,
    minimum_samples: int = 3,
    minimum_span_sec: float = 0.20,
    stability_tolerance_m: float = 0.005,
) -> SurfaceDistanceAggregate:
    """Validate distinct post-settle frames and derive one correction."""
    for label, value in (
        ("Target surface distance", target_distance_m),
        ("Maximum correction step", maximum_step_m),
        ("Surface-distance tolerance", tolerance_m),
        ("Minimum sampling span", minimum_span_sec),
        ("Distance stability tolerance", stability_tolerance_m),
    ):
        require_positive_finite_distance(value, label)
    if (
        isinstance(minimum_samples, bool)
        or not isinstance(minimum_samples, int)
        or minimum_samples < 3
    ):
        raise ValueError(
            "At least three surface-distance frames are required"
        )

    distinct = {}
    for sample in samples:
        if not isinstance(sample, SurfaceDistanceSample):
            raise TypeError(
                "Surface-distance aggregate requires measured samples"
            )
        distinct[sample.stamp_seconds] = sample
    ordered = [distinct[stamp] for stamp in sorted(distinct)]
    if len(ordered) < minimum_samples:
        raise ValueError(
            f"Need at least {minimum_samples} distinct post-settle depth frames"
        )
    selected = _recent_sample_window(
        ordered,
        minimum_samples,
        minimum_span_sec,
    )
    frames = {sample.frame_id for sample in selected}
    if len(frames) != 1:
        raise ValueError("Surface-distance frames do not share one frame")
    sample_span = selected[-1].stamp_seconds - selected[0].stamp_seconds
    if sample_span + 1e-9 < minimum_span_sec:
        raise ValueError(
            "Depth frames do not span the required sampling window"
        )

    distances = np.array(
        [sample.distance_m for sample in selected],
        dtype=float,
    )
    if not np.all(np.isfinite(distances)):
        raise ValueError("Surface-distance samples must be finite")
    minimum_distance = float(np.min(distances))
    maximum_distance = float(np.max(distances))
    peak_to_peak = maximum_distance - minimum_distance
    if peak_to_peak > stability_tolerance_m:
        raise ValueError(
            "Surface-distance frames are unstable: "
            f"peak-to-peak {peak_to_peak * 1000.0:.2f} mm > "
            f"{stability_tolerance_m * 1000.0:.2f} mm limit; "
            f"distance range {minimum_distance * 1000.0:.2f}–"
            f"{maximum_distance * 1000.0:.2f} mm across "
            f"{len(selected)} selected frames spanning {sample_span:.3f} s"
        )

    errors = distances - target_distance_m
    directions = {
        1 if error > tolerance_m else -1
        for error in errors
        if abs(error) > tolerance_m
    }
    if len(directions) > 1:
        raise ValueError(
            "Surface-distance samples disagree about correction direction"
        )

    distance = float(np.median(distances))
    verified = bool(np.all(np.abs(errors) <= tolerance_m))
    correction = bounded_surface_distance_correction(
        distance,
        target_distance_m,
        maximum_step_m,
        tolerance_m=tolerance_m,
    )
    if verified and correction.inward_correction_m != 0.0:
        raise RuntimeError("Verified distance produced a correction")

    fitted_samples = [
        sample
        for sample in selected
        if sample.surface_plane_probe is not None
    ]
    representative = _representative_fitted_sample(
        fitted_samples,
        distance,
    )
    plane = (
        representative.surface_plane_probe
        if representative is not None
        else None
    )
    return SurfaceDistanceAggregate(
        distance_m=distance,
        frame_id=selected[-1].frame_id,
        sample_count=len(selected),
        sample_span_sec=sample_span,
        peak_to_peak_m=peak_to_peak,
        verified=verified,
        correction=correction,
        surface_plane_probe=plane,
    )


def _representative_fitted_sample(samples, median_distance_m):
    if not samples:
        return None
    return min(
        samples,
        key=lambda sample: (
            abs(sample.distance_m - median_distance_m),
            -sample.stamp_seconds,
        ),
    )


def _recent_sample_window(samples, minimum_samples, minimum_span_sec):
    newest_stamp = samples[-1].stamp_seconds
    for index in range(len(samples) - 2, -1, -1):
        if (
            len(samples) - index >= minimum_samples
            and newest_stamp - samples[index].stamp_seconds + 1e-9
            >= minimum_span_sec
        ):
            return samples[index:]
    return samples
