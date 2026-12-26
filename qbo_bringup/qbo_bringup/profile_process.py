"""Linux process supervision for one ROS launch (no ROS imports)."""
import os
import signal
import subprocess
import time
from pathlib import Path

STATE_STOPPED = 0
STATE_STARTING = 1
STATE_RUNNING = 2
STATE_STOPPING = 3
STATE_ERROR = 4


class ProfileProcess:
    """Own one launch process and its original POSIX process group."""

    START_GRACE = 0.5
    INT_TIMEOUT = 12.0
    TERM_TIMEOUT = 3.0
    KILL_TIMEOUT = 2.0

    def __init__(self, profile_name, launch_file_path, logger):
        self.profile_name = profile_name
        self.launch_file_path = launch_file_path
        self.logger = logger
        self.process = None
        self.state = STATE_STOPPED
        self._pgid = None

    def _command(self):
        # We signal the isolated launch leader, not the terminal's foreground
        # group. In noninteractive mode ROS launch forwards SIGINT to its nodes.
        return ['ros2', 'launch', '--noninteractive', self.launch_file_path]

    def _group_alive(self):
        # poll() reaps our direct child. Remember the group even if its
        # leader has exited: children can still be in the original group.
        if self.process is not None and self.process.poll() is None:
            return True
        if self._pgid is None:
            return False
        try:
            os.killpg(self._pgid, 0)
        except ProcessLookupError:
            self._pgid = None
            return False
        # A zombie cannot hold hardware or respond to signals; its own
        # parent/init must reap it. Check Linux /proc for live group members.
        # Avoid treating an orphan zombie as a permanently running group.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdecimal():
                continue
            try:
                fields = (entry / 'stat').read_text(errors='replace').rsplit(')', 1)[1].split()
            except (FileNotFoundError, ProcessLookupError):
                continue
            if int(fields[2]) == self._pgid and fields[0] not in ('Z', 'X'):
                return True
        self._pgid = None
        return False

    def _wait_gone(self, timeout):
        deadline = time.monotonic() + timeout
        while self._group_alive():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            time.sleep(min(0.05, remaining))
        return True

    def _signal_group(self, sig):
        if self._pgid is not None:
            try:
                os.killpg(self._pgid, sig)
            except ProcessLookupError:
                pass

    def start(self):
        """RUNNING means launch survived a short grace, not hardware ready."""
        if self.state not in (STATE_STOPPED, STATE_ERROR):
            return False
        try:
            if self._group_alive():
                self.logger.error(f"Cannot start {self.profile_name}: previous group still alive")
                return False
            self.state = STATE_STARTING
            self.logger.info(f"Starting profile {self.profile_name} from {self.launch_file_path}")
            # Inherit stdout/stderr: no unread pipes or discarded errors.
            self.process = subprocess.Popen(self._command(), start_new_session=True)
            self._pgid = self.process.pid
            try:
                code = self.process.wait(timeout=self.START_GRACE)
            except subprocess.TimeoutExpired:
                self.state = STATE_RUNNING
                self.logger.info(f"Profile {self.profile_name} launch running (PID: {self.process.pid})")
                return True
            self.logger.error(f"Profile {self.profile_name} exited during startup (code: {code})")
            # Clean up any same-group children even for an early exit.
            self.stop()
            self.state = STATE_ERROR
            return False
        except Exception as exc:
            self.state = STATE_ERROR
            self.logger.error(f"Failed to start profile {self.profile_name}: {exc}")
            return False

    def get_state(self):
        if self.state == STATE_RUNNING and self.process.poll() is not None:
            self.state = STATE_ERROR
            self.logger.warn(
                f"Profile {self.profile_name} process terminated unexpectedly "
                f"(code: {self.process.returncode})"
            )
        return self.state

    def stop(self):
        """Stop the launch leader first, then escalate for its original group."""
        self.state = STATE_STOPPING
        try:
            if self._group_alive():
                self.logger.info(f"Stopping profile {self.profile_name}")
                if self.process is not None and self.process.poll() is None:
                    # Let ROS launch manage the shutdown of its own nodes.
                    self.process.send_signal(signal.SIGINT)
                    gone = self._wait_gone(self.INT_TIMEOUT)
                else:
                    gone = False
                if not gone:
                    self.logger.warn(f"Profile {self.profile_name}: escalating to SIGTERM")
                    self._signal_group(signal.SIGTERM)
                    gone = self._wait_gone(self.TERM_TIMEOUT)
                if not gone:
                    self.logger.warn(f"Profile {self.profile_name}: escalating to SIGKILL")
                    self._signal_group(signal.SIGKILL)
                    if not self._wait_gone(self.KILL_TIMEOUT):
                        raise RuntimeError("live process group remains after SIGKILL")
            self.state = STATE_STOPPED
            self.logger.info(f"Profile {self.profile_name} stopped successfully")
            return True
        except Exception as exc:
            self.state = STATE_ERROR
            self.logger.error(f"Failed to stop profile {self.profile_name}: {exc}")
            return False
