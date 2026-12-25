"""ReSpeaker USB session and recovery policy, independent of ROS."""
import logging
import math
import time

from .probe import Probe


class ReSpeakerSession:
    """One sequential USB owner; never reset USB or write microphone controls."""

    def __init__(self, find_device, dispose_device, log=None, *,
                 reconnect_interval_s=2.0, startup_settle_s=2.0,
                 led_check_interval_s=2.0, clock=time.monotonic):
        intervals = (reconnect_interval_s, startup_settle_s, led_check_interval_s)
        if not all(math.isfinite(v) for v in intervals) or (
                reconnect_interval_s <= 0 or startup_settle_s < 0
                or led_check_interval_s <= 0):
            raise ValueError('Invalid USB recovery intervals')
        self.find_device = find_device
        self.dispose_device = dispose_device
        self.log = log or (lambda level, message: None)
        self.clock = clock
        self.reconnect_interval = reconnect_interval_s
        self.settle_interval = startup_settle_s
        self.led_check_interval = led_check_interval_s
        self.dev = self.probe = None
        self.next_connect = 0.0
        self.ready_at = 0.0
        self.mute_known = False
        self.muted = True
        self.led_effect = None
        self.last_led_check = None
        self.next_led_check = 0.0
        self.state = 'disconnected'
        self.error = 'Waiting for USB'
        self.last_usb_error = ''
        self.logging_failures = 0
        self.last_logging_error = ''
        self.version = ''
        self.attempts = self.connections = self.failures = 0
        self.led_corrections = self.samples = self.vad_samples = 0

    @property
    def connected(self):
        return self.probe is not None

    @property
    def dark(self):
        """Last verified firmware mode, not a physical light sensor."""
        return (self.connected and self.mute_known and not self.muted
                and self.led_effect == 0 and self.last_led_check is not None
                and self.clock() - self.last_led_check <= self.led_check_interval + 0.5)

    @property
    def reconnects(self):
        return max(0, self.connections - 1)

    def _emit_log(self, level, message):
        # Logging is observability, never a prerequisite for USB recovery.
        try:
            self.log(level, message)
        except Exception as exc:
            self.logging_failures += 1
            self.last_logging_error = str(exc)
            try:
                # Do not call the same ROS logger again on failure.
                logging.getLogger(__name__).error(
                    'Log callback failed (%s): %s; event: %s', level, exc, message)
            except Exception:
                # Even a failing fallback handler must not stop acquisition.
                pass

    def _state(self, state, message, level='info'):
        changed = (state, message) != (self.state, self.error)
        self.state, self.error = state, message
        if changed:
            self._emit_log(level, message)

    def _forget_led(self):
        self.led_effect = None
        self.last_led_check = None
        self.next_led_check = 0.0

    def close(self):
        """Release only this libusb handle. No reset, unmute or LED writes."""
        if self.dev is not None:
            try:
                self.dispose_device(self.dev)
            except Exception as exc:
                self._emit_log('warning', f'USB handle release: {exc}')
        self.dev = self.probe = None
        self.mute_known = False
        self.muted = True
        self._forget_led()
        self.version = ''
        self.next_connect = self.clock() + self.reconnect_interval

    def _connect(self):
        self.attempts += 1
        self.dev = self.find_device()
        self.probe = Probe(self.dev)
        self.version = '.'.join(map(str, self.probe.read('VERSION')))
        self.connections += 1
        self.ready_at = self.clock() + self.settle_interval
        self._forget_led()
        self._state('settling', f'USB connected (firmware {self.version}, '
                    f'connection #{self.connections}); stabilizing for '
                    f'{self.settle_interval:g} s')

    def _check_led(self):
        old = self.led_effect
        mode = self.probe.read('LED_EFFECT')[0]
        self.led_effect = mode
        if mode != 0:
            # The shared transport checks physical mute immediately before
            # every write and verifies the result by reading it back.
            self.probe.write_led('LED_EFFECT', 0, verbose=False)
            self.led_effect = 0
            self.led_corrections += 1
            if old == 0:
                self._emit_log('warning', f'LED mode drift ({mode} -> 0), corrected')
            else:
                self._emit_log('info', f'LED mode {mode} -> 0, confirmed')
        self.last_led_check = self.clock()
        self.next_led_check = self.last_led_check + self.led_check_interval

    def poll(self):
        """Return (raw angle or None, current VAD); never reuse a stale sample."""
        try:
            if not self.connected:
                if self.clock() < self.next_connect:
                    return None, False
                self._connect()
            mute = self.probe.read('GPO_READ_VALUES')[1]
            if mute not in (0, 1):
                raise RuntimeError('Invalid mute state')
            self.mute_known = True
            self.muted = bool(mute)
            if self.muted:
                # The firmware's physical mute indication must take priority.
                self._forget_led()
                self._state('muted', 'Physical mute active')
                return None, False
            if self.clock() < self.ready_at:
                self._state('settling', f'USB connected (firmware {self.version}, '
                            f'connection #{self.connections}); stabilizing for '
                            f'{self.settle_interval:g} s')
                return None, False
            if self.clock() >= self.next_led_check or not self.dark:
                self._check_led()
            angle, vad = self.probe.read('DOA_VALUE')
            if not 0 <= angle < 360 or vad not in (0, 1):
                raise RuntimeError('Invalid DoA/VAD')
            self.samples += 1
            self.vad_samples += int(vad)
            self._state('ready', 'Acoustic acquisition active; LED mode 0 confirmed')
            return angle, bool(vad)
        except Exception as exc:
            was_connected = self.state != 'disconnected'
            self.last_usb_error = str(exc)
            self.failures += 1
            self.close()
            # Log a lost session even if the next discovery fails differently,
            # but avoid flooding logs on identical retries while unplugged.
            prefix = 'USB lost' if was_connected else 'USB unavailable'
            self._state('disconnected', f'{prefix}: {exc}; retry in '
                        f'{self.reconnect_interval:g} s', 'warning')
            return None, False


def ros_azimuth_rad(raw_deg, offset_deg=90.0, clockwise=True):
    """Head-relative azimuth: zero forward, positive left, in [-pi, pi)."""
    delta = offset_deg - raw_deg if clockwise else raw_deg - offset_deg
    return math.radians((delta + 180) % 360 - 180)
