"""Transient probe-point setup poses and frame conversion helpers."""

from dataclasses import dataclass

from fault_detector_spot.inspection.geometry.pose import (
    add_vectors,
    compose_poses,
    inverse_pose,
    probe_pose_to_hand_pose,
    relative_pose,
    scale_vector,
    subtract_vectors,
)
from fault_detector_spot.shared.geometry.rotation import (
    multiply_quaternions,
    rotate_vector,
)
from fault_detector_spot.shared.geometry.models import (
    PoseData,
    Vector3Data,
)
from fault_detector_spot.inspection.sensing.surface_distance_validation import (
    validate_surface_distance_pair,
)
from .reference_view_surface_target import ReferenceSurfaceTarget


@dataclass(frozen=True)
class ReferenceProbeSetup:
    """User-adjustable transient poses for one selected surface point."""

    surface_target: ReferenceSurfaceTarget | None
    safe_approach_pose_object: PoseData
    aligned_preapproach_pose_object: PoseData | None
    probe_pose_object: PoseData | None
    safe_approach_approved: bool = False
    surface_alignment_approved: bool = False
    probe_pose_approved: bool = False
    fully_custom: bool = False


def initialize_reference_probe_setup(
    surface_target: ReferenceSurfaceTarget,
) -> ReferenceProbeSetup:
    """Create transient setup state from already-resolved probe poses."""
    _validate_surface_target(surface_target)
    aligned_pose = PoseData(
        position=surface_target.aligned_preapproach_pose_object.position,
        orientation=surface_target.aligned_preapproach_pose_object.orientation,
    )
    probe_pose = PoseData(
        position=surface_target.target_pose_object.position,
        orientation=surface_target.target_pose_object.orientation,
    )
    return ReferenceProbeSetup(
        surface_target=surface_target,
        safe_approach_pose_object=aligned_pose,
        aligned_preapproach_pose_object=aligned_pose,
        probe_pose_object=probe_pose,
    )


def approve_safe_approach_pose(
    setup: ReferenceProbeSetup,
    current_probe_pose_object: PoseData,
) -> ReferenceProbeSetup:
    """Use the current probe pose as the obstacle-safe approach pose."""
    _validate_setup(setup)
    current_probe_pose_object.validate()
    return ReferenceProbeSetup(
        surface_target=setup.surface_target,
        safe_approach_pose_object=current_probe_pose_object,
        aligned_preapproach_pose_object=(
            setup.aligned_preapproach_pose_object
        ),
        probe_pose_object=setup.probe_pose_object,
        safe_approach_approved=True,
        surface_alignment_approved=setup.surface_alignment_approved,
        probe_pose_approved=setup.probe_pose_approved,
    )


def approve_surface_alignment_pose(
    setup: ReferenceProbeSetup,
    current_probe_pose_object: PoseData,
) -> ReferenceProbeSetup:
    """Use the current aligned pose and rebuild the probe pose."""
    _validate_setup(setup)
    current_probe_pose_object.validate()
    distance_delta = _distance_delta(setup.surface_target)
    inward = rotate_vector(
        current_probe_pose_object.orientation,
        Vector3Data(x=1.0, y=0.0, z=0.0),
    )
    probe_position = add_vectors(
        current_probe_pose_object.position,
        scale_vector(inward, distance_delta),
    )
    orientation = current_probe_pose_object.orientation
    return ReferenceProbeSetup(
        surface_target=setup.surface_target,
        safe_approach_pose_object=setup.safe_approach_pose_object,
        aligned_preapproach_pose_object=current_probe_pose_object,
        probe_pose_object=PoseData(
            position=probe_position,
            orientation=orientation,
        ),
        safe_approach_approved=setup.safe_approach_approved,
        surface_alignment_approved=True,
        probe_pose_approved=False,
    )


def approve_probe_pose(
    setup: ReferenceProbeSetup,
    current_probe_pose_object: PoseData,
) -> ReferenceProbeSetup:
    """Use the current probe pose and rebuild its aligned pre-approach pose."""
    _validate_setup(setup)
    current_probe_pose_object.validate()
    aligned_pose = derive_aligned_preapproach_pose(
        current_probe_pose_object,
        setup.surface_target.target_surface_distance_m,
        setup.surface_target.aligned_preapproach_distance_m,
    )
    return ReferenceProbeSetup(
        surface_target=setup.surface_target,
        safe_approach_pose_object=setup.safe_approach_pose_object,
        aligned_preapproach_pose_object=aligned_pose,
        probe_pose_object=current_probe_pose_object,
        safe_approach_approved=setup.safe_approach_approved,
        surface_alignment_approved=True,
        probe_pose_approved=True,
    )


def derive_aligned_preapproach_pose(
    probe_pose_object: PoseData,
    target_surface_distance_m: float,
    aligned_preapproach_distance_m: float,
) -> PoseData:
    """Derive the aligned pose from shared alignment and two distances."""
    probe_pose_object.validate()
    distance_delta = _validated_distance_delta(
        target_surface_distance_m,
        aligned_preapproach_distance_m,
    )
    inward = rotate_vector(
        probe_pose_object.orientation,
        Vector3Data(x=1.0, y=0.0, z=0.0),
    )
    result = PoseData(
        position=subtract_vectors(
            probe_pose_object.position,
            scale_vector(inward, distance_delta),
        ),
        orientation=probe_pose_object.orientation,
    )
    result.validate()
    return result


def _distance_delta(surface_target: ReferenceSurfaceTarget) -> float:
    _validate_surface_target(surface_target)
    return _validated_distance_delta(
        surface_target.target_surface_distance_m,
        surface_target.aligned_preapproach_distance_m,
    )


def _validated_distance_delta(
    target_surface_distance_m: float,
    aligned_preapproach_distance_m: float,
) -> float:
    return validate_surface_distance_pair(
        target_surface_distance_m,
        aligned_preapproach_distance_m,
    )


def _validate_setup(setup: ReferenceProbeSetup) -> None:
    if setup is None:
        raise ValueError("No transient probe setup is available")
    _validate_surface_target(setup.surface_target)
    setup.safe_approach_pose_object.validate()
    setup.aligned_preapproach_pose_object.validate()
    setup.probe_pose_object.validate()


def _validate_surface_target(surface_target: ReferenceSurfaceTarget) -> None:
    if surface_target is None:
        raise ValueError("No surface target is available")
    surface_target.surface_point_object.validate()
    surface_target.outward_direction_object.validate()
    surface_target.target_pose_object.validate()
    surface_target.aligned_preapproach_pose_object.validate()
    _validated_distance_delta(
        surface_target.target_surface_distance_m,
        surface_target.aligned_preapproach_distance_m,
    )


__all__ = [
    "ReferenceProbeSetup",
    "add_vectors",
    "approve_probe_pose",
    "approve_safe_approach_pose",
    "approve_surface_alignment_pose",
    "compose_poses",
    "derive_aligned_preapproach_pose",
    "initialize_reference_probe_setup",
    "inverse_pose",
    "multiply_quaternions",
    "probe_pose_to_hand_pose",
    "relative_pose",
    "rotate_vector",
    "scale_vector",
    "subtract_vectors",
]
