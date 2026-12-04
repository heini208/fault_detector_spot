# Generated tests

This directory groups the remaining regression and infrastructure tests outside
the [thesis verification workflows](../workflows/README.md). These existing tests
remain part of the full suite; moving them does not remove their coverage.

From the package root, after sourcing the ROS workspace:

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q \
  "test/generated tests" \
  --ignore="test/generated tests/test_preview_executor_responsiveness.py"
```

The excluded preview test creates local ROS nodes and is run separately using
the command in the [verification guide](../../documentation/testing.md).

Shared fixtures and test data stay in `test/`. The parent `conftest.py` makes
this directory available for existing helper imports, including when only the
workflow tests are selected. Keep shell paths quoted because the directory name
contains a space.
