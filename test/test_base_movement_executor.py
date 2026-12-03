"""Focused tests for BaseMovementExecutor lifecycle."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from bosdyn.api import robot_command_pb2
from bosdyn_spot_api_msgs.conversions import convert
from geometry_msgs.msg import PoseStamped
from rclpy.task import Future as ManualFuture
from spot_msgs.action import RobotCommand

from fault_detector_spot.navigation.base_motion_planner import (
    BaseMovementPlan,
)
from fault_detector_spot.navigation.base_movement_executor import (
    BaseMovementExecutor,
    BaseMovementOutcome,
)
from fault_detector_spot.navigation.base_pose_source import BasePoseSample
from fault_detector_spot.shared.geometry.models import PoseData
from fault_detector_spot.navigation.posture_state_source import (
    PostureState,
)
from fault_detector_spot.shared.geometry.movement_geometry import (
    MovementGeometryUnavailable,
)


class ReadyHeight:
    """Height already verified; isolate existing movement lifecycle tests."""
    def sample(self, _now):
        return object()

    def at_nominal_height(self, _sample):
        return True

    def require_reset(self):
        pass

    def begin_confirmation(self, _stamp):
        pass

    def confirm_reset(self, _now):
        return True


class FakeGoalHandle:

    def __init__(self, result_future, accepted=True):
        self.accepted = accepted
        self._result_future = result_future
        self.cancel_calls = 0

    def get_result_async(self):
        return self._result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return ManualFuture()


class FakeActionClient:

    def __init__(self, send_future):
        self.send_future = send_future
        self.send_calls = 0

    def wait_for_server(self, timeout_sec=0.0):
        assert timeout_sec == 0.0
        return True

    def send_goal_async(self, goal):
        self.last_goal = goal
        self.send_calls += 1
        return self.send_future


class FakePostureStateSource:

    def __init__(
        self,
        state,
        last_received_at=0.0,
        stale=False,
    ):
        self.state = state
        self.last_received_at = last_received_at
        self.stale = stale

    def posture(self):
        if self.stale:
            return None
        return self.state

    def is_stale(self):
        return self.stale


class ManualClock:

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


def action_result(*, success=True, status=GoalStatus.STATUS_SUCCEEDED):
    return RobotCommand.Impl.GetResultService.Response(
        status=status, result=RobotCommand.Result(success=success),
    )


def movement_plan(executor):
    target = PoseStamped()
    target.header.frame_id = "odom"
    target.pose.orientation.w = 1.0
    return BaseMovementPlan(
        target=target,
        linear_speed_mps=0.1,
        profile=executor.walking_profiles.for_move(),
    )


def make_executor(**overrides):
    clock, send, result = ManualClock(), ManualFuture(), ManualFuture()
    client = FakeActionClient(send)
    posture = FakePostureStateSource(PostureState.STANDING)
    executor = BaseMovementExecutor(**(dict(
        height_readiness=ReadyHeight(), tf_listener=object(), action_client=client,
        posture_state_source=posture, monotonic_clock=clock, ros_time_sec=clock,
    ) | overrides))
    executor._build_stand_goal = executor._build_sit_goal = lambda: object()
    return SimpleNamespace(executor=executor, clock=clock, client=client, posture=posture,
                           send=send, result=result, handle=FakeGoalHandle(result))


def stationary_source(clock):
    return SimpleNamespace(sample=lambda: BasePoseSample(
        0.0, 0.0, 0.0, clock.now, PoseData.identity(),
    ))


@pytest.fixture
def rig():
    return make_executor()


@pytest.mark.parametrize("posture", ["stand", "sit"])
def test_posture_success_settles_ownership_and_allows_next_command(rig, posture):
    executor = rig.executor
    del executor._build_stand_goal, executor._build_sit_goal
    assert getattr(executor, posture)().outcome is BaseMovementOutcome.RUNNING
    assert rig.client.send_calls == 1
    native = robot_command_pb2.RobotCommand()
    convert(rig.client.last_goal.command, native)
    assert native.synchronized_command.mobility_command.HasField(f"{posture}_request")
    assert executor.stand().outcome is BaseMovementOutcome.BUSY
    rig.send.set_result(rig.handle)
    assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    rig.result.set_result(action_result())
    assert executor.poll().outcome is BaseMovementOutcome.SUCCESS
    assert not executor.active and executor.goals_settled() and executor.execution_idle
    rig.client.send_future = ManualFuture()
    assert getattr(executor, posture)().outcome is BaseMovementOutcome.RUNNING
    assert rig.client.send_calls == 2


@pytest.mark.parametrize("initial_posture", [PostureState.STANDING, PostureState.SITTING])
def test_relative_resolves_plan_only_after_reported_standing(rig, initial_posture):
    executor = rig.executor
    rig.posture.state = initial_posture
    command, built = object(), []
    plan = movement_plan(executor)
    executor.motion_planner.resolve_relative = lambda value: built.append(value) or plan
    executor.motion_planner.build_goal = lambda value, robot_name="": object()
    assert executor.relative(command).outcome is BaseMovementOutcome.RUNNING
    assert rig.client.send_calls == 1
    if initial_posture is PostureState.SITTING:
        assert built == []
        rig.send.set_result(rig.handle)
        assert executor.poll().outcome is BaseMovementOutcome.RUNNING
        rig.result.set_result(action_result())
        waiting = executor.poll()
        assert waiting.outcome is BaseMovementOutcome.RUNNING and "standing" in waiting.detail
        assert built == []
        rig.posture.state = PostureState.STANDING
        rig.client.send_future = ManualFuture()
        assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    assert built == [command] and executor._movement_plan is plan
    assert rig.client.send_calls == (2 if initial_posture is PostureState.SITTING else 1)


@pytest.mark.parametrize("missing", ["posture", "geometry"])
def test_relative_waits_boundedly_for_readiness_without_sending_movement(missing):
    rig = make_executor(ready_state_timeout_sec=2.0)
    executor = rig.executor
    resolve = Mock(return_value=movement_plan(executor))
    executor.motion_planner.resolve_relative = resolve
    if missing == "posture":
        rig.posture.state, rig.posture.last_received_at, rig.posture.stale = None, None, True
    else:
        resolve.side_effect = MovementGeometryUnavailable("Waiting for TF: body -> odom")
    assert executor.relative(object()).outcome is BaseMovementOutcome.RUNNING
    assert rig.client.send_calls == 0
    rig.clock.now = 1.0
    assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    rig.clock.now = 2.0
    failed = executor.poll()
    assert "2.0 s" in failed.detail
    if missing == "posture":
        assert failed.outcome is BaseMovementOutcome.POSTURE_STATE_UNAVAILABLE
        resolve.assert_not_called()
    else:
        assert failed.outcome is BaseMovementOutcome.EXECUTION_ERROR
        assert "body -> odom" in failed.detail
        assert executor.execution_idle
    assert rig.client.send_calls == 0 and not executor.active


def test_stand_confirmation_requires_reported_standing():
    rig = make_executor(ready_standing_timeout_sec=2.0)
    executor = rig.executor
    rig.posture.state = PostureState.SITTING
    executor.motion_planner.resolve_relative = lambda _: movement_plan(executor)
    executor.relative(object())
    rig.send.set_result(rig.handle)
    assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    rig.result.set_result(action_result())
    assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    rig.clock.now = 2.0
    failed = executor.poll()
    assert failed.outcome is BaseMovementOutcome.MOTION_FAILED
    assert "did not report STANDING" in failed.detail
    assert not executor.active


@pytest.mark.parametrize("accepted_before_cancel", [False, True])
def test_cancel_keeps_ownership_until_terminal_without_claiming_physical_stop(rig, accepted_before_cancel):
    executor = rig.executor
    if accepted_before_cancel:
        rig.send.set_result(rig.handle)
    assert executor.stand().outcome is BaseMovementOutcome.RUNNING
    assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    executor.cancel()
    assert executor.active
    assert executor.sit().outcome is BaseMovementOutcome.BUSY
    assert rig.handle.cancel_calls == int(accepted_before_cancel)
    if not accepted_before_cancel:
        rig.send.set_result(rig.handle)
    assert rig.handle.cancel_calls == 1 and executor.active
    rig.result.set_result(action_result(success=False, status=GoalStatus.STATUS_CANCELED))
    assert not executor.active and executor.goals_settled()
    assert not executor.execution_idle


@pytest.mark.parametrize("phase", ["goal_response", "result"])
@pytest.mark.parametrize("explicit_cancel", [False, True])
def test_timeout_retains_ownership_until_result_and_explicit_cancel_finishes_without_poll(phase, explicit_cancel):
    rig = make_executor(**{f"{phase}_timeout_sec": 1.0})
    executor = rig.executor
    if phase == "result":
        rig.send.set_result(rig.handle)
    assert executor.stand().outcome is BaseMovementOutcome.RUNNING
    assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    rig.clock.now = 1.0
    assert executor.poll().outcome is BaseMovementOutcome.RUNNING
    assert executor.active and executor.sit().outcome is BaseMovementOutcome.BUSY
    if phase == "goal_response":
        rig.send.set_result(rig.handle)
    assert rig.handle.cancel_calls == 1 and executor.active
    if explicit_cancel:
        executor.cancel()
    rig.result.set_result(action_result(success=False, status=GoalStatus.STATUS_CANCELED))
    if not explicit_cancel:
        assert executor.active
        terminal = executor.poll()
        assert terminal.outcome is getattr(BaseMovementOutcome, f"{phase.upper()}_TIMEOUT")
    assert not executor.active


def test_absolute_base_retry_uses_odom_pose_without_relative_resolution(rig):
    from fault_detector_spot.application.behaviour_tree.commands.move_to_pose_command import MoveToPoseCommand
    from fault_detector_spot.application.commanding.command_ids import CommandID
    from fault_detector_spot.application.commanding.semantic_command import (
        SemanticCommand, StampedPose, CommandVector3, CommandQuaternion,
    )
    from builtin_interfaces.msg import Time

    executor = rig.executor
    command = MoveToPoseCommand(SemanticCommand(
        CommandID.MOVE_BASE_TO_POSE, walking_profile="precision",
        offset=StampedPose(frame_id="odom", position=CommandVector3(x=3.0, y=-2.0),
                           orientation=CommandQuaternion(z=1.0)),
    ), Time())
    built = []
    executor.motion_planner.build_goal = lambda plan, robot_name="": built.append(plan) or object()
    assert executor.absolute(command).outcome is BaseMovementOutcome.RUNNING
    assert built[0].target == command.offset
    assert built[0].profile == executor.motion_planner.walking_profiles.for_move(override="precision")
    command.offset.pose.position.x = 99.0
    assert built[0].target.pose.position.x == 3.0


def test_shutdown_base_retains_late_action_without_cancelling_or_waiting_for_pose(rig):
    executor = rig.executor
    executor.base_pose_source = stationary_source(rig.clock)
    executor.stand()
    executor.begin_shutdown()
    executor.begin_shutdown()
    assert not executor.poll_shutdown()[0]
    assert executor.stand().outcome is BaseMovementOutcome.BUSY
    rig.send.set_result(rig.handle)
    executor.request_cancel()
    executor.cancel()
    assert executor.poll().outcome is BaseMovementOutcome.BUSY
    assert rig.handle.cancel_calls == 0
    rig.clock.now = 1.0
    assert not executor.poll_shutdown()[0]
    rig.result.set_result(action_result(success=False, status=GoalStatus.STATUS_CANCELED))
    assert not executor.poll_shutdown()[0]
    rig.clock.now = 1.6
    assert not executor.poll_shutdown()[0]
    executor.shutdown()
    executor.shutdown()
    assert executor.stand().outcome is BaseMovementOutcome.BUSY


@pytest.mark.parametrize("stop_unconfirmed", [False, True])
def test_shutdown_preserves_prior_stop_certainty_without_querying_robot_feedback(stop_unconfirmed):
    source = SimpleNamespace(sample=Mock(side_effect=AssertionError("Lifecycle cannot require robot feedback")))
    rig = make_executor(base_pose_source=source)
    executor = rig.executor
    executor._stop_unconfirmed = stop_unconfirmed  # Prior motion may still require physical proof.
    executor.begin_shutdown()
    for value in (0.0, 0.5, 10.0):
        rig.clock.now = value
        assert executor.poll_shutdown()[0] is not stop_unconfirmed
    executor.shutdown()
    executor.shutdown()
    assert executor.execution_idle is not stop_unconfirmed
    source.sample.assert_not_called()
    assert rig.client.send_calls == 0


def test_shutdown_suppresses_prior_base_cancel_callback_after_late_acceptance(rig):
    executor = rig.executor
    executor.stand()
    executor.request_cancel()
    executor.cancel()
    executor.begin_shutdown()
    rig.send.set_result(rig.handle)
    assert rig.handle.cancel_calls == 0
    assert not executor.poll_shutdown()[0]
    executor.shutdown()


def test_confirmed_shutdown_authorization_survives_child_state_source_teardown():
    rig = make_executor()
    source = stationary_source(rig.clock)
    executor = rig.executor
    executor.base_pose_source = source
    executor._stop_unconfirmed = True
    executor.begin_stop_confirmation()
    rig.clock.now = 0.1
    assert not executor.poll_stop_confirmation()[0]
    rig.clock.now = 0.7
    assert executor.poll_stop_confirmation()[0]
    executor.begin_shutdown()
    assert executor.poll_shutdown()[0]
    # Freeze physical stop proof before a child state source is torn down.
    source.sample = Mock(side_effect=AssertionError("Child state source is gone"))
    rig.clock.now = 10.0
    executor.shutdown(stop_confirmed=True)
    executor.shutdown(stop_confirmed=True)
    source.sample.assert_not_called()
    assert executor.execution_idle
    assert executor.stand().outcome is BaseMovementOutcome.BUSY
