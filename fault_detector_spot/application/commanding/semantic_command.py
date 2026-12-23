"""ROS-independent semantic robot command model."""

import math
from dataclasses import dataclass, field

from fault_detector_spot.application.commanding.command_ids import CommandID
from fault_detector_spot.navigation.body_height import validate_body_height


def _finite(value, label):
    normalized = float(value)
    if not math.isfinite(normalized):
        raise ValueError(f"{label} must be finite")
    return normalized


@dataclass(frozen=True)
class CommandVector3:
    """Plain three-dimensional command vector."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def __post_init__(self):
        object.__setattr__(self, "x", _finite(self.x, "Vector x"))
        object.__setattr__(self, "y", _finite(self.y, "Vector y"))
        object.__setattr__(self, "z", _finite(self.z, "Vector z"))


@dataclass(frozen=True)
class CommandQuaternion:
    """Plain command quaternion without ROS ownership."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    w: float = 0.0

    def __post_init__(self):
        object.__setattr__(self, "x", _finite(self.x, "Quaternion x"))
        object.__setattr__(self, "y", _finite(self.y, "Quaternion y"))
        object.__setattr__(self, "z", _finite(self.z, "Quaternion z"))
        object.__setattr__(self, "w", _finite(self.w, "Quaternion w"))


@dataclass(frozen=True)
class StampedPose:
    """Plain stamped pose used by semantic commands."""

    frame_id: str = ""
    stamp_sec: int = 0
    stamp_nanosec: int = 0
    position: CommandVector3 = field(default_factory=CommandVector3)
    orientation: CommandQuaternion = field(
        default_factory=CommandQuaternion
    )

    def __post_init__(self):
        if not isinstance(self.frame_id, str):
            raise TypeError("Pose frame ID must be a string")
        if isinstance(self.stamp_sec, bool) or not isinstance(
            self.stamp_sec, int
        ):
            raise TypeError("Pose stamp seconds must be an integer")
        if isinstance(self.stamp_nanosec, bool) or not isinstance(
            self.stamp_nanosec, int
        ):
            raise TypeError("Pose stamp nanoseconds must be an integer")
        if self.stamp_nanosec < 0 or self.stamp_nanosec >= 1_000_000_000:
            raise ValueError(
                "Pose stamp nanoseconds must be in [0, 1000000000)"
            )
        if not isinstance(self.position, CommandVector3):
            raise TypeError("Pose position must be CommandVector3")
        if not isinstance(self.orientation, CommandQuaternion):
            raise TypeError(
                "Pose orientation must be CommandQuaternion"
            )
        object.__setattr__(self, "frame_id", self.frame_id.strip())


@dataclass(frozen=True)
class SemanticTag:
    """Plain AprilTag selection and observed pose."""

    id: int
    pose: StampedPose

    def __post_init__(self):
        if isinstance(self.id, bool) or not isinstance(self.id, int):
            raise TypeError("Tag ID must be an integer")
        if self.id < 0:
            raise ValueError("Tag ID must not be negative")
        if not isinstance(self.pose, StampedPose):
            raise TypeError("Tag pose must be a StampedPose")


@dataclass(frozen=True)
class InspectionSelection:
    """Persisted inspection target selected by a semantic command."""

    object_id: str = ""
    routine_id: str = ""
    probe_point_id: str = ""

    def __post_init__(self):
        for name, value in (
            ("object_id", self.object_id),
            ("routine_id", self.routine_id),
            ("probe_point_id", self.probe_point_id),
        ):
            if not isinstance(value, str):
                raise TypeError(f"{name} must be a string")
            object.__setattr__(self, name, value.strip())


@dataclass(frozen=True)
class SemanticCommand:
    """Application-owned robot command independent of ROS messages."""

    command_id: CommandID
    tag: SemanticTag | None = None
    offset: StampedPose = field(default_factory=StampedPose)
    orientation_mode: str = ""
    wait_time: float = 0.0
    retries: int = 0
    target_surface_distance_m: float = 0.0
    surface_tolerance_m: float = 0.0
    aligned_preapproach_distance_m: float = 0.0
    map_name: str = ""
    mapping_rviz: bool = True
    waypoint_name: str = ""
    inspection: InspectionSelection = field(
        default_factory=InspectionSelection
    )
    motion_sensor_id: str = ""
    body_height_m: float = 0.0
    tag_position_tolerance_m: float = 0.01
    precision_mode: bool = False
    precision_orientation_tolerance_rad: float = math.radians(2.0)
    arm_speed_scale: float = 1.0
    walking_profile: str = ""
    pre_approach_offsets: tuple[StampedPose, ...] = ()
    pre_approach_tolerances_m: tuple[float, ...] = ()
    pre_approach_speed_scales: tuple[float, ...] = ()
    pre_approach_precision_modes: tuple[bool, ...] = ()
    ignore_environment_collisions: bool = False

    def __post_init__(self):
        if type(self.mapping_rviz) is not bool:
            raise TypeError("Mapping RViz must be a boolean")
        if not isinstance(self.precision_mode, bool):
            raise TypeError("Precision mode must be a boolean")
        if (not math.isfinite(self.precision_orientation_tolerance_rad)
                or self.precision_orientation_tolerance_rad <= 0):
            raise ValueError("Precision orientation tolerance must be positive and finite")
        if (not isinstance(self.pre_approach_precision_modes, tuple)
                or any(not isinstance(value, bool) for value in self.pre_approach_precision_modes)):
            raise TypeError("Path precision modes must be a tuple of booleans")
        if (self.pre_approach_precision_modes
                and len(self.pre_approach_precision_modes) != len(self.pre_approach_offsets)):
            raise ValueError("Path precision modes must match path offsets")
        if not isinstance(self.ignore_environment_collisions, bool):
            raise TypeError("Ignore environment collisions must be a boolean")
        if isinstance(self.retries, bool) or not isinstance(self.retries, int) or not 0 <= self.retries <= 100:
            raise ValueError("Retries must be an integer between 0 and 100")
        if self.command_id == CommandID.EXECUTE_PROBE_POINT:
            if not math.isfinite(self.wait_time) or self.wait_time <= 0:
                raise ValueError("Recording duration must be positive and finite")
            if not all((self.inspection.object_id, self.inspection.routine_id, self.inspection.probe_point_id)):
                raise ValueError("Probe execution requires object, routine and probe point IDs")
        if self.pre_approach_speed_scales and len(self.pre_approach_speed_scales) != len(self.pre_approach_offsets):
            raise ValueError("Path speeds must match path offsets")
        if any(not math.isfinite(v) or not 0 < v <= 1 for v in self.pre_approach_speed_scales):
            raise ValueError("Path speed scales must be in (0, 1]")
        if self.pre_approach_tolerances_m and len(self.pre_approach_tolerances_m) != len(self.pre_approach_offsets):
            raise ValueError("Each path offset requires its own tolerance")
        if any(not math.isfinite(value) or value <= 0 for value in self.pre_approach_tolerances_m):
            raise ValueError("Path tolerances must be positive and finite")
        if not math.isfinite(self.tag_position_tolerance_m) or self.tag_position_tolerance_m <= 0:
            raise ValueError("Tag position tolerance must be positive and finite")
        if not math.isfinite(self.arm_speed_scale) or not 0 < self.arm_speed_scale <= 1:
            raise ValueError("Arm speed scale must be in (0, 1]")
        if self.walking_profile not in ("", "normal", "precision"):
            raise ValueError("Walking profile must be empty, normal or precision")
        try:
            command_id = CommandID(self.command_id)
        except (TypeError, ValueError) as exception:
            raise ValueError(
                f"Unsupported command ID: {self.command_id!r}"
            ) from exception
        if not isinstance(self.pre_approach_offsets, tuple) or any(
            not isinstance(pose, StampedPose) for pose in self.pre_approach_offsets
        ):
            raise TypeError("Pre-approach offsets must be a tuple of stamped poses")
        if self.pre_approach_offsets and command_id is not CommandID.FOLLOW_MOVE_TO_TAG_PATH:
            raise ValueError("Paths require a follow-move-to-tag-path command")
        if self.tag is not None and not isinstance(
            self.tag, SemanticTag
        ):
            raise TypeError("Command tag must be SemanticTag or None")
        if not isinstance(self.offset, StampedPose):
            raise TypeError("Command offset must be StampedPose")
        if command_id in (CommandID.MOVE_ARM_TO_POSE, CommandID.MOVE_BASE_TO_POSE):
            if self.offset.frame_id != "odom":
                raise ValueError("Absolute movement requires an odom-frame target")
            q = self.offset.orientation
            if not math.isclose(sum(v * v for v in (q.x, q.y, q.z, q.w)), 1.0, abs_tol=1e-5):
                raise ValueError("Absolute movement requires a unit quaternion")
        if not isinstance(self.orientation_mode, str):
            raise TypeError("Orientation mode must be a string")
        if not isinstance(self.map_name, str):
            raise TypeError("Map name must be a string")
        if not isinstance(self.waypoint_name, str):
            raise TypeError("Waypoint name must be a string")
        if not isinstance(self.inspection, InspectionSelection):
            raise TypeError(
                "Inspection selection must be InspectionSelection"
            )
        if (command_id is CommandID.START_SENSOR_RECORDING
                and self.inspection != InspectionSelection()):
            raise ValueError(
                "Standalone recording cannot specify object, routine or probe point IDs. "
                "Execute a probe point for object-relative recording."
            )
        if not isinstance(self.motion_sensor_id, str):
            raise TypeError("Motion sensor ID must be a string")
        object.__setattr__(self, "body_height_m", validate_body_height(self.body_height_m))
        object.__setattr__(self, "command_id", command_id)
        object.__setattr__(
            self,
            "orientation_mode",
            self.orientation_mode.strip(),
        )
        object.__setattr__(self, "wait_time", _finite(
            self.wait_time,
            "Wait time",
        ))
        object.__setattr__(
            self,
            "target_surface_distance_m",
            _finite(
                self.target_surface_distance_m,
                "Target surface distance",
            ),
        )
        object.__setattr__(
            self,
            "surface_tolerance_m",
            _finite(
                self.surface_tolerance_m,
                "Surface tolerance",
            ),
        )
        object.__setattr__(
            self,
            "aligned_preapproach_distance_m",
            _finite(
                self.aligned_preapproach_distance_m,
                "Aligned pre-approach distance",
            ),
        )
        object.__setattr__(self, "map_name", self.map_name.strip())
        object.__setattr__(
            self,
            "waypoint_name",
            self.waypoint_name.strip(),
        )
        object.__setattr__(
            self,
            "motion_sensor_id",
            self.motion_sensor_id.strip(),
        )


__all__ = [
    "CommandQuaternion",
    "CommandVector3",
    "InspectionSelection",
    "SemanticCommand",
    "SemanticTag",
    "StampedPose",
]
