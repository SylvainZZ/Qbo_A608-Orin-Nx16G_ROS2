#!/usr/bin/env python3
"""Measure ROS 2 Launch process supervision without launching Qbo hardware.

Run explicitly on the Jetson, with Qbo application nodes stopped. This script
uses the installed ProfileProcess and exclusively generated Python fixtures.
It is an observational audit, not a hardware or ROS-node readiness test.
"""

import ctypes
import json
import logging
import os
from pathlib import Path
import sys
import tempfile
import time

from qbo_bringup.profile_process import ProfileProcess, STATE_ERROR, STATE_RUNNING

# Only this temporary child script is launched. It never imports ROS, opens
# devices, or sends commands. A bounded lifetime backs up cooperative cleanup.
CHILD_SOURCE = """import json, os, pathlib, signal, sys, time
directory = pathlib.Path(sys.argv[1])
name = sys.argv[2]
def stop(*_):
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
stat = pathlib.Path('/proc/self/stat').read_text().rsplit(')', 1)[1].split()
info = dict(pid=os.getpid(), pgid=os.getpgrp(), sid=os.getsid(0), start=stat[19])
tmp = directory / (name + '.tmp')
tmp.write_text(json.dumps(info))
tmp.replace(directory / (name + '.json'))
deadline = time.monotonic() + 90
while time.monotonic() < deadline:
    if (directory / 'finish').exists():
        sys.exit(0)
    if (directory / ('exit_' + name)).exists():
        sys.exit(7)
    time.sleep(0.05)
"""


def proc_stat(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text(errors='replace').rsplit(')', 1)[1].split()
    except (FileNotFoundError, ProcessLookupError):
        return None


def alive(info):
    stat = proc_stat(info['pid'])
    return stat is not None and stat[19] == info['start'] and stat[0] not in ('Z', 'X')


def wait_until(predicate, seconds):
    deadline = time.monotonic() + seconds
    while not predicate():
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.05)
    return True


def markers(directory):
    result = {}
    for name in ('a', 'b'):
        path = directory / f'{name}.json'
        if path.is_file():
            result[name] = json.loads(path.read_text())
    return result


def emit(event, **details):
    print(json.dumps({'event': event, **details}, sort_keys=True), flush=True)


def adopt_orphans():
    # The audit itself is a Linux subreaper, so children orphaned by the
    # fixture launch can be reaped here, including on systems with a weak init.
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(36, 1, 0, 0, 0) != 0:  # PR_SET_CHILD_SUBREAPER
        raise OSError(ctypes.get_errno(), 'cannot set test subreaper')


def reap_adopted():
    while True:
        try:
            pid, _ = os.waitpid(-1, os.WNOHANG)
        except ChildProcessError:
            return True
        if not pid:
            return False


def make_launch(directory):
    child = directory / 'fixture_child.py'
    child.write_text(CHILD_SOURCE)
    launch = directory / 'fixture.launch.py'
    commands = [
        [sys.executable, str(child), str(directory), name] for name in ('a', 'b')
    ]
    launch.write_text(
        'from launch import LaunchDescription\n'
        'from launch.actions import ExecuteProcess\n'
        'def generate_launch_description():\n'
        f'    commands = {commands!r}\n'
        '    return LaunchDescription([ExecuteProcess(cmd=cmd, output="screen") '
        'for cmd in commands])\n'
    )
    return launch


def scenario(name, root, logger):
    directory = root / name
    directory.mkdir()
    proc = ProfileProcess('AUDIT_FIXTURE', str(make_launch(directory)), logger)
    cleanup_ok = False
    result = None
    try:
        start = time.monotonic()
        if not proc.start():
            raise RuntimeError('fixture launch did not start')
        if not wait_until(lambda: len(markers(directory)) == 2, 20):
            raise RuntimeError('fixture readiness timeout (two markers required)')
        infos = markers(directory)
        if not all(alive(info) for info in infos.values()):
            raise RuntimeError('a fixture exited before the measurement')
        leader = proc.process.pid
        emit('ready', scenario=name, launch_pid=leader,
             launch_pgid=os.getpgid(leader), launch_sid=os.getsid(leader),
             children=infos, elapsed_s=round(time.monotonic() - start, 3))

        if name == 'child_exit':
            # Ask only child a of our own temporary launch to exit.
            (directory / 'exit_a').touch()
            if not wait_until(lambda: not alive(infos['a']), 5):
                raise RuntimeError('fixture child did not exit')
            time.sleep(1)
            state = proc.get_state()
            emit('child_exit', launch_state=state,
                 launch_alive=proc.process.poll() is None,
                 sibling_alive=alive(infos['b']))
        elif name == 'leader_exit':
            # Direct Popen child owned by this script; never a Qbo manager/node.
            proc.process.kill()
            proc.process.wait(timeout=5)
            state = proc.get_state()
            emit('leader_exit', launch_state=state,
                 live_children=[n for n, info in infos.items() if alive(info)])
            if state != STATE_ERROR:
                raise RuntimeError('dead fixture launch not detected as ERROR')

        start = time.monotonic()
        stopped = proc.stop()
        # Separate the measured stop from the safety cleanup below.
        elapsed = round(time.monotonic() - start, 3)
        at_return = [n for n, info in infos.items() if alive(info)]
        # Report both immediate and persisting residuals, before the fixture
        # safety net is applied. Two seconds is an observation window.
        wait_until(lambda: all(not alive(info) for info in infos.values()), 2)
        remaining = [n for n, info in infos.items() if alive(info)]
        emit('profile_stop', scenario=name, success=stopped,
             elapsed_s=elapsed, live_children_at_return=at_return,
             live_children_after_2s=remaining)
        result = stopped and not remaining
    finally:
        # Independent cooperative safety net for fixtures, including children
        # put in a separate session by ROS launch. Never signal unrelated PIDs.
        (directory / 'finish').touch()
        if proc.process is not None and proc.process.poll() is None:
            proc.stop()
        # Reap all descendants adopted by this standalone audit process, even
        # fixtures that have not yet written their ready markers.
        def cleanup_complete():
            if proc.process is not None and proc.process.poll() is None:
                return False
            reaped = reap_adopted()
            return reaped and all(not alive(info) for info in markers(directory).values())

        cleanup_ok = wait_until(cleanup_complete, 5)
        remaining = [n for n, info in markers(directory).items() if alive(info)]
        emit('fixture_cleanup', scenario=name, success=cleanup_ok, live_children=remaining)

    if not cleanup_ok:
        raise RuntimeError('fixture safety cleanup incomplete; fixtures have a 90 s lifetime')
    return result


def main():
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    logger = logging.getLogger('qbo_phase3c1')
    adopt_orphans()
    # Do not remove the marker directory on an abnormal/incomplete cleanup:
    # any late fixture still sees finish and also has a 90 s lifetime.
    root = Path(tempfile.mkdtemp(prefix='qbo-phase3c1-'))
    emit('start', fixture_directory=str(root), python=sys.executable,
         running_state=STATE_RUNNING, error_state=STATE_ERROR)
    results = {}
    try:
        for name in ('nominal', 'child_exit', 'leader_exit'):
            results[name] = scenario(name, root, logger)
    except (Exception, KeyboardInterrupt) as exc:
        emit('incomplete', reason=str(exc), results=results, fixture_directory=str(root))
        return 1
    # Keep small marker records for inspection, not installed or ROS files.
    emit('summary', results=results,
         observation='child_exit launch state is measured, not a readiness guarantee',
         fixture_directory=str(root))
    return 0 if all(results.values()) else 2


if __name__ == '__main__':
    sys.exit(main())
