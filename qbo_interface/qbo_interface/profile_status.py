"""One bounded, read-only ManageProfile request across HTTP and ROS threads.

Only the ROS executor calls the client. HTTP submits a single job and
awaits a concurrent Future. No ROS imports, mutating action or automatic
request is present in this bridge.
"""

from concurrent.futures import Future
from dataclasses import dataclass
from threading import Lock
import time


SERVICE_NAME = '/qbo_bringup/manage_profile'
STATUS_PROFILES = frozenset({
    'MINIMAL', 'VISION', 'VOICE_INPUT', 'VOICE_OUTPUT', 'CONVERSATION_ENGINE',
})
STATUS_TIMEOUT_S = 3.0
HTTP_TIMEOUT_S = STATUS_TIMEOUT_S + 0.5


def valid_profile(profile):
    return type(profile) is str and profile in STATUS_PROFILES


def status_error(code, outcome, message, profile=None):
    return code, {
        'profile': profile, 'action': 'STATUS', 'outcome': outcome,
        'success': False, 'message': message, 'profile_state': None,
        'active_nodes': [], 'failed_nodes': [],
    }


def _completed(value):
    future = Future()
    future.set_result(value)
    return future


@dataclass
class _Job:
    profile: str
    deadline: float
    result: Future
    ros_future: object = None


class ProfileStatusBridge:
    """One outstanding STATUS at most; no backlog or blocking ROS wait."""

    def __init__(self, client, request_factory, clock=time.monotonic):
        self._client = client
        self._request_factory = request_factory
        self._clock = clock
        self._lock = Lock()
        self._job = None
        self._closed = False

    def submit(self, profile):
        """HTTP thread: reserve a slot, never call a ROS API here."""
        if not valid_profile(profile):
            return _completed(status_error(400, 'invalid', 'Profil non autorisé.'))
        with self._lock:
            if self._closed:
                return _completed(status_error(503, 'unavailable', 'Interface arrêtée.', profile))
            if self._job is not None:
                return _completed(status_error(409, 'busy', 'Consultation STATUS déjà en cours.', profile))
            job = _Job(profile, self._clock() + STATUS_TIMEOUT_S, Future())
            self._job = job
            return job.result

    def _ready(self):
        try:
            return bool(self._client.service_is_ready())
        except Exception:
            return None

    def snapshot(self):
        """ROS owner: discovery is independent of /diagnostics and of STATUS."""
        with self._lock:
            busy = self._job is not None
            closed = self._closed
        return {'available': None if closed else self._ready(), 'busy': busy}

    def _finish(self, job, result):
        with self._lock:
            if self._job is not job:
                return
            self._job = None
        job.result.set_result(result)

    def _detach(self, job):
        # Local rclpy pending-response cleanup, NOT remote cancellation.
        if job.ros_future is not None:
            self._client.remove_pending_request(job.ros_future)

    def tick(self):
        """ROS executor only, called between spin_once iterations."""
        with self._lock:
            job = self._job
        if job is None:
            return

        try:
            # Even queued (not yet sent) requests have a bounded lifetime.
            if self._clock() >= job.deadline:
                self._detach(job)
                self._finish(job, status_error(504, 'timeout', 'Délai STATUS dépassé.', job.profile))
                return

            if job.ros_future is None:
                if self._ready() is not True:
                    self._finish(job, status_error(503, 'unavailable',
                                                   'Service ManageProfile non découvert.', job.profile))
                    return
                request = self._request_factory()
                request.profile_name = job.profile
                request.action = 'STATUS'
                request.target_nodes = []
                job.ros_future = self._client.call_async(request)

            if not job.ros_future.done():
                return
            response = job.ros_future.result()
            # Preserve the manager's actual fields; an error reply is a reply,
            # not an HTTP/ROS transport failure or a change to the live cache.
            result = {
                'profile': job.profile, 'action': 'STATUS', 'outcome': 'response',
                'success': response.success, 'message': response.message,
                'profile_state': response.profile_state,
                'active_nodes': list(response.active_nodes),
                'failed_nodes': list(response.failed_nodes),
            }
            self._finish(job, (200, result))
        except Exception:
            try:
                self._detach(job)
            except Exception:
                pass
            self._finish(job, status_error(502, 'error', 'Erreur de consultation ROS.', job.profile))

    def close(self):
        """After ROS spin has stopped, release any waiting HTTP request."""
        with self._lock:
            self._closed = True
            job = self._job
        if job is not None:
            try:
                self._detach(job)
            except Exception:
                pass
            self._finish(job, status_error(503, 'unavailable', 'Interface arrêtée.', job.profile))
