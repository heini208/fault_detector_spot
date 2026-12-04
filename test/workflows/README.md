# Thesis workflow tests

Start here to review the main system behaviors. The
[workflow verification guide](../../documentation/testing.md) maps these files
to all 15 thesis feature groups and provides the corresponding manual checks.

From the package root, after sourcing the ROS workspace:

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest -p no:rerunfailures -q test/workflows
```

These are existing scenarios moved from the parent directory, plus a selected
execution sequence separated from its larger module. Each is collected once.
Hardware, processes, transport and time use controlled boundaries; this folder
is not a physical end-to-end demonstration. Supporting numerical, protocol and
failure tests remain in `test/` and are included by the full offline command in
the guide. Shared fixtures remain in the parent directory.
