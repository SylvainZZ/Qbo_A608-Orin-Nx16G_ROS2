"""Single bounded ManageProfile request across HTTP and ROS threads."""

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
COMMAND_TIMEOUT_S = 25.0
COMMAND_HTTP_TIMEOUT_S = COMMAND_TIMEOUT_S + 1.0
MUTATIONS = frozenset({"START", "STOP", "RESTART"})


def valid_profile(profile):
    return type(profile) is str and profile in STATUS_PROFILES


def status_error(code, outcome, message, profile=None, action="STATUS"):
    return code, {
        'profile': profile, 'action': action, 'outcome': outcome,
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
    action: str = "STATUS"
    authorized: object = None
    dispatched: bool = False


class ProfileStatusBridge:
    """One global slot; no backlog, automatic command or blocking ROS wait."""

    def __init__(self, client, request_factory, clock=time.monotonic, marker=None, guard=None):
        self._client = client
        self._request_factory = request_factory
        self._clock = clock
        self._lock = Lock()
        self._job = None
        self._closed = False
        self._marker = marker
        self._guard = guard
        self._reconciled_status = None

    def submit(self, profile, action="STATUS", authorized=None):
        """HTTP thread: reserve a slot, never call a ROS API here."""
        if not valid_profile(profile):
            return _completed(status_error(400, 'invalid', 'Profil non autorisé.', action=action))
        if action != 'STATUS' and (action not in MUTATIONS | {'RECONCILE'}
                                  or self._marker is None or authorized is None):
            return _completed(status_error(403, 'forbidden', 'Action non autorisée.', profile, action))
        with self._lock:
            if self._closed:
                return _completed(status_error(503, 'unavailable', 'Interface arrêtée.', profile, action))
            if self._job is not None:
                return _completed(status_error(409, 'busy', 'Une demande ManageProfile est déjà en cours.', profile, action))
            job = _Job(profile, self._clock() + (STATUS_TIMEOUT_S if action == "STATUS" else COMMAND_TIMEOUT_S),
                       Future(), action=action, authorized=authorized)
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

    def control_snapshot(self):
        # Called on ROS owner; independent of the historical STATUS payload.
        with self._lock:
            job = self._job
        reason = self._guard(None) if self._guard else 'Pilotage non configuré.'
        marker = self._marker.data if self._marker else None
        return {'allowed': reason is None and marker is None and self._ready() is True,
                'reason': reason, 'uncertain': marker if job is None or job.action not in MUTATIONS else None,
                'busy': job is not None,
                'can_reconcile': bool(marker and self._recent_status(marker.get('profile')))}

    def _recent_status(self, profile):
        return (self._reconciled_status is not None and self._reconciled_status[0] == profile
                and self._clock() - self._reconciled_status[1] <= 30.0)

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

    def _fail(self, job, code, outcome, text):
        self._finish(job, status_error(code, outcome, text, job.profile, job.action))

    def tick(self):
        """ROS executor only, called between spin_once iterations."""
        with self._lock:
            job = self._job
        if job is None:
            return

        mutating = job.action in MUTATIONS
        try:
            if self._clock() >= job.deadline:
                self._detach(job)
                if job.dispatched and mutating:
                    self._fail(job, 504, 'indeterminate', 'Résultat indéterminé ; vérifier STATUS et diagnostics.')
                else:
                    self._fail(job, 504, 'timeout', 'Délai dépassé avant réponse.')
                return

            if job.ros_future is None:
                if self._ready() is not True:
                    self._fail(job, 503, 'unavailable', 'Service ManageProfile non découvert.')
                    return
                if job.action != 'STATUS':
                    if not job.authorized():
                        self._fail(job, 401, 'unauthorized', 'Autorisation expirée ou révoquée.')
                        return
                    reason = self._guard(job.profile) if self._guard else 'Pilotage indisponible.'
                    if reason is not None:
                        self._fail(job, 409, 'blocked', reason)
                        return
                    if job.action == 'RECONCILE':
                        mark = self._marker.data
                        if not mark or mark.get('profile') != job.profile or not self._recent_status(job.profile):
                            self._fail(job, 409, 'blocked', 'Consulter STATUS du profil incertain avant réconciliation.')
                            return
                        self._marker.clear()
                        self._reconciled_status = None
                        self._finish(job, (200, {'profile': job.profile, 'action': job.action,
                                                'outcome': 'reconciled', 'success': True,
                                                'message': 'Verrou d’incertitude levé explicitement.'}))
                        return
                    if self._marker.data is not None:
                        self._fail(job, 409, 'indeterminate', 'Commande précédente à réconcilier.')
                        return
                    self._marker.mark(job.profile, job.action)
                    self._reconciled_status = None
                    # Recheck after the synchronous disk write, before DDS send.
                    if not job.authorized() or self._clock() >= job.deadline:
                        self._marker.clear()
                        self._fail(job, 401, 'unauthorized', 'Autorisation perdue avant envoi.')
                        return
                    reason = self._guard(job.profile)
                    if reason is not None:
                        self._marker.clear()
                        self._fail(job, 409, 'blocked', reason)
                        return
                request = self._request_factory()
                request.profile_name = job.profile
                request.action = job.action
                request.target_nodes = []
                # A call_async exception is ambiguous once send is attempted.
                job.dispatched = True
                job.ros_future = self._client.call_async(request)

            if not job.ros_future.done():
                return
            response = job.ros_future.result()
            result = {
                'profile': job.profile, 'action': job.action, 'outcome': 'response',
                'success': response.success, 'message': response.message,
                'profile_state': response.profile_state,
                'active_nodes': list(response.active_nodes),
                'failed_nodes': list(response.failed_nodes),
            }
            if mutating:
                self._marker.clear()
            elif self._marker and self._marker.data and self._marker.data.get('profile') == job.profile:
                if response.success and response.profile_state in range(5):
                    self._reconciled_status = (job.profile, self._clock())
            self._finish(job, (200, result))
        except Exception:
            try:
                self._detach(job)
            except Exception:
                pass
            if (mutating and (job.dispatched or self._marker.data is not None)):
                self._fail(job, 502, 'indeterminate', 'Résultat non confirmé ; verrou conservé.')
            else:
                self._fail(job, 502, 'error', 'Erreur de consultation ou de contrôle ROS.')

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
            self._fail(job, 503, 'indeterminate' if job.dispatched and job.action in MUTATIONS else 'unavailable',
                       'Interface arrêtée ; vérifier le résultat de toute commande transmise.')
