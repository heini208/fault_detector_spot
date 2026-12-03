"""Tests for owned subprocess-group shutdown."""

import os
import select
import signal
import subprocess
import sys

import pytest

from fault_detector_spot.shared.ros.process_lifecycle import (
    is_process_group_running,
    terminate_process_group,
)


@pytest.mark.parametrize("ignore_sigterm", [False, True], ids=["terminate", "kill"])
def test_termination_waits_for_descendants_after_launcher_exits(ignore_sigterm):
    child_code = (
        'import os,signal,time; '
        'signal.signal(signal.SIGINT, signal.SIG_IGN); '
        + ('signal.signal(signal.SIGTERM, signal.SIG_IGN); ' if ignore_sigterm else '')
        + 'print(os.getpid(), flush=True); '
        'time.sleep(60)'
    )
    launcher_code = (
        'import subprocess,sys; '
        f'subprocess.Popen([sys.executable, "-c", {child_code!r}])'
    )
    process = subprocess.Popen(
        [sys.executable, '-c', launcher_code],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )

    try:
        # Only the child announces readiness, after installing its handlers.
        assert select.select([process.stdout], [], [], 2.0)[0], "Child did not become ready"
        child_pid = int(os.read(process.stdout.fileno(), 128))
        process.wait(timeout=2.0)
        os.kill(child_pid, 0)  # The descendant outlives its already-reaped launcher.
        assert is_process_group_running(process)

        assert terminate_process_group(
            process,
            interrupt_timeout_sec=0.2,
            terminate_timeout_sec=0.2,
            kill_timeout_sec=1.0,
        )
        # Do not use the liveness helper under test as the shutdown oracle.
        with pytest.raises(ProcessLookupError):
            os.kill(child_pid, 0)
        with pytest.raises(ProcessLookupError):
            os.killpg(process.pid, 0)
    finally:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=2.0)
        process.stdout.close()
