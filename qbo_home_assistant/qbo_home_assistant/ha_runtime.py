"""Thread-owned asyncio loop for ROS callbacks; finite read and stop deadlines."""
from __future__ import annotations

import asyncio
import concurrent.futures
import threading
import logging

from .ha_websocket import HAError


ROS_READ_TIMEOUT_S = 12.0  # greater than transport request deadline; below HomeExecutor 15 s
STOP_TIMEOUT_S = 8.0


class AsyncRuntime:
    """Run a supervisor and submit read-only work to its owning event loop."""

    def __init__(self, supervisor):
        self.supervisor = supervisor
        self._started = threading.Event()
        self._stopping = threading.Event()
        self._loop = None
        self._task = None
        self._thread = threading.Thread(target=self._run, name="ha_asyncio", daemon=True)
        self._thread.start()
        if not self._started.wait(2.0):
            self._stopping.set()
            raise HAError("RUNTIME_START_FAILED")

    def _run(self):
        async def main():
            self._loop = asyncio.get_running_loop()
            self._task = asyncio.current_task()
            self._started.set()
            if not self._stopping.is_set():
                await self.supervisor.run()

        try:
            asyncio.run(main())
        except asyncio.CancelledError:
            pass
        except Exception:
            logging.getLogger(__name__).error("HA runtime stopped unexpectedly")
        finally:
            self._stopping.set()

    def read(self, method, *args, timeout=ROS_READ_TIMEOUT_S):
        if self._stopping.is_set() or self._loop is None or not self._thread.is_alive():
            raise HAError("NOT_READY")
        coroutine = method(*args)
        try:
            future = asyncio.run_coroutine_threadsafe(coroutine, self._loop)
        except RuntimeError:
            coroutine.close()
            raise HAError("NOT_READY") from None
        try:
            return future.result(timeout=timeout)
        except concurrent.futures.TimeoutError:
            future.cancel()
            raise HAError("ROS_TIMEOUT") from None
        except concurrent.futures.CancelledError:
            raise HAError("NOT_READY") from None

    def stop(self):
        self._stopping.set()
        if self._loop is not None and self._task is not None:
            try:
                self._loop.call_soon_threadsafe(self._task.cancel)
            except RuntimeError:
                pass
        self._thread.join(STOP_TIMEOUT_S)
        return not self._thread.is_alive()
