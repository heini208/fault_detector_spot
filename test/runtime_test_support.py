"""Small deterministic doubles shared by execution and application tests."""


class ManualClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class ImmediateRuntimeOperations:
    """Complete runtime callbacks immediately, exposing their result on poll."""

    def __init__(self):
        self._operation = None
        self._result = None
        self._error = None

    def begin_runtime_operation(self, name, callback, *args):
        if self._operation is not None:
            return False
        self._operation = name
        try:
            self._result = callback(*args)
        except Exception as exception:
            self._error = exception
        return True

    def poll_runtime_operation(self, name):
        assert name == self._operation
        self._operation = None
        if self._error is not None:
            error = self._error
            self._error = None
            raise error
        result = self._result
        self._result = None
        return result
