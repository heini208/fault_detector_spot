"""Shared behavior-tree lifecycle for compound probe executions."""

import time

from py_trees.common import Status

from fault_detector_spot.manipulation.behaviours.arm_movement_behaviour import (
    ArmMovementBehaviour,
)


class ProbeExecutionBehaviour(ArmMovementBehaviour):
    """Tick a probe execution while retaining the shared arm resource owner.

    Concrete adapters select their command, config and execution types, and
    interpret operation-specific results and continuation evidence.
    """

    def __init__(
        self,
        name: str,
        robot_name=None,
        robot_command_resources=None,
        surface_source=None,
        config=None,
        monotonic_clock=time.monotonic,
    ):
        super().__init__(
            name,
            robot_name=str(robot_name or ""),
            robot_command_resources=robot_command_resources,
        )
        self._configured_robot_name = robot_name
        self.surface_source = surface_source
        self.config = config
        if not callable(monotonic_clock):
            raise TypeError("Monotonic clock must be callable")
        self._clock = monotonic_clock
        self._execution = None
        self._command = None
        self._initialise_error = ""
        if self.config is not None:
            self.config.validate()

    def setup(self, **kwargs):
        super().setup(**kwargs)
        if self._configured_robot_name is None:
            if not self.node.has_parameter("close_surface.robot_name"):
                self.node.declare_parameter("close_surface.robot_name", "")
            self.robot_name = str(
                self.node.get_parameter("close_surface.robot_name").value
            ).strip()
        self._ensure_executor()
        if self.surface_source is None:
            self.surface_source = (
                self.robot_command_resources.get_probe_surface_source(self.node)
            )
        if self.config is None:
            self.config = self.CONFIG_TYPE.from_node(self.node)
        self._ensure_execution()

    def initialise(self):
        super().initialise()
        self._command = None
        self._initialise_error = ""
        try:
            command = self._last_command()
            if not isinstance(command, self.COMMAND_TYPE):
                raise RuntimeError(
                    f"Expected {self.COMMAND_TYPE.__name__}, got "
                    f"{type(command).__name__}"
                )
            self._command = command
            self.feedback_message = "Resolving active probe attachment"
        except Exception as exception:
            self._initialise_error = str(exception)

    def update(self) -> Status:
        try:
            if self._initialise_error:
                return self._fail_workflow(self._initialise_error)
            self._ensure_executor()
            if self.surface_source is None:
                return self._fail_workflow(
                    f"{self.EXECUTION_LABEL} surface source is not configured"
                )
            if self.config is None:
                return self._fail_workflow(
                    f"{self.EXECUTION_LABEL} configuration is not available"
                )
            self._ensure_execution()
            result = (
                self._execution.poll()
                if self._started
                else self._execution.start(self._command)
            )
            status = self._apply_execution_result(result)
            self._started = status is Status.RUNNING
            return status
        except Exception as exception:
            return self._fail_workflow(str(exception))

    def terminate(self, new_status: Status):
        if (
            new_status is Status.INVALID
            and self._execution is not None
            and self._execution.active
        ):
            self._execution.cancel()
        self._started = False

    def shutdown(self):
        if self._execution is not None and self._execution.active:
            self._execution.cancel()
        self._started = False
        self._initialise_error = ""

    def _ensure_execution(self) -> None:
        if self._execution is not None:
            return
        self._execution = self.EXECUTION_TYPE(
            self.executor,
            self.surface_source,
            self.config,
            monotonic_clock=self._clock,
            logger=self.node.get_logger() if self.node is not None else None,
        )

    def _fail_workflow(self, detail: str, *, continuation_safe=False) -> Status:
        if self._execution is not None and self._execution.active:
            self._execution.cancel()
            continuation_safe = False
        self._started = False
        status = super()._fail(detail)
        if self._command is not None:
            self._command.continuation_safe = continuation_safe
        return status

    def _apply_execution_result(self, result) -> Status:
        raise NotImplementedError


__all__ = ["ProbeExecutionBehaviour"]
