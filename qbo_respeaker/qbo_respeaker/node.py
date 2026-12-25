"""Read-only acoustic observations, with LED extinction on connection."""
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from qbo_msgs.msg import SoundDirection
import usb.core
import usb.util

from .probe import Probe


class ReSpeakerNode(Node):
    def __init__(self):
        super().__init__('qbo_respeaker')
        for name, value in (
            ('polling_rate_hz', 10.0), ('reconnect_interval_s', 2.0),
            ('doa_offset_deg', 90.0), ('doa_clockwise', True),
            ('frame_id', 'respeaker_link'),
        ):
            self.declare_parameter(name, value)
        rate = float(self.get_parameter('polling_rate_hz').value)
        self.reconnect = float(self.get_parameter('reconnect_interval_s').value)
        if not 0 < rate <= 10 or self.reconnect <= 0:
            raise ValueError('Invalid polling/reconnect rate')
        self.offset = float(self.get_parameter('doa_offset_deg').value)
        self.clockwise = self.get_parameter('doa_clockwise').value
        self.frame = self.get_parameter('frame_id').value
        self.pub = self.create_publisher(SoundDirection, '~/doa', 10)
        self.vad_pub = self.create_publisher(Bool, '~/vad', 10)
        self.mute_pub = self.create_publisher(Bool, '~/mute', 10)
        self.diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.dev = self.probe = None
        self.next_connect = 0.0
        self.dark = False
        self.mute_known = False
        self.muted = True
        self.error = 'Waiting for USB'
        self.failures = 0
        self.version = ''
        self.create_timer(1.0 / rate, self.poll)
        self.create_timer(1.0, self.diagnostics)

    def disconnect(self):
        if self.dev is not None:
            try:
                usb.util.dispose_resources(self.dev)
            except Exception:
                pass
        self.dev = self.probe = None
        self.dark = False
        self.mute_known = False
        self.muted = True
        self.next_connect = time.monotonic() + self.reconnect

    def connect(self):
        devices = list(usb.core.find(find_all=True, idVendor=0x2886, idProduct=0x001a))
        if len(devices) != 1:
            raise RuntimeError(f'Expected one ReSpeaker, found {len(devices)}')
        self.dev = devices[0]
        self.probe = Probe(self.dev)
        self.version = '.'.join(map(str, self.probe.read('VERSION')))
        self.dark = False

    def publish(self, angle=None, vad=False):
        msg = SoundDirection()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.connected = self.probe is not None
        msg.mute_known = self.mute_known
        msg.muted = self.muted
        msg.vad = bool(vad and self.mute_known and not self.muted)
        msg.valid = bool(msg.connected and self.dark and msg.vad and angle is not None)
        msg.raw_azimuth_deg = float(angle) if angle is not None else math.nan
        msg.azimuth_rad = math.nan
        if msg.valid:
            delta = self.offset - angle if self.clockwise else angle - self.offset
            msg.azimuth_rad = math.radians((delta + 180) % 360 - 180)
        self.pub.publish(msg)
        self.vad_pub.publish(Bool(data=msg.vad))
        # Fail closed on unknown mute; consult atomic observation for validity.
        self.mute_pub.publish(Bool(data=not self.mute_known or self.muted))

    def poll(self):
        try:
            if self.probe is None:
                if time.monotonic() < self.next_connect:
                    self.publish()
                    return
                self.connect()
            mute = self.probe.read('GPO_READ_VALUES')[1]
            if mute not in (0, 1):
                raise RuntimeError('Invalid mute state')
            self.mute_known = True
            self.muted = bool(mute)
            if self.muted:
                self.dark = False
                self.error = 'Physical mute active'
                self.publish()
                return
            if not self.dark:
                self.probe.write_led('LED_EFFECT', 0, verbose=False)
                self.dark = True
            angle, vad = self.probe.read('DOA_VALUE')
            if not 0 <= angle < 360 or vad not in (0, 1):
                raise RuntimeError('Invalid DoA/VAD')
            self.error = ''
            self.publish(angle, bool(vad))
        except Exception as exc:
            self.error = str(exc)
            self.failures += 1
            self.disconnect()
            self.publish()

    def diagnostics(self):
        s = DiagnosticStatus()
        s.name = 'qbo_respeaker: USB'
        s.hardware_id = '2886:001a'
        s.level = DiagnosticStatus.ERROR if self.probe is None else (
            DiagnosticStatus.WARN if self.muted or not self.dark else DiagnosticStatus.OK)
        s.message = self.error or 'Acoustic acquisition active; LEDs off'
        s.values = [KeyValue(key=k, value=str(v)) for k, v in (
            ('firmware', self.version), ('connected', self.probe is not None),
            ('mute_known', self.mute_known), ('muted', self.muted),
            ('led_off_confirmed', self.dark), ('failures', self.failures))]
        a = DiagnosticArray()
        a.header.stamp = self.get_clock().now().to_msg()
        a.status = [s]
        self.diag.publish(a)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ReSpeakerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.disconnect()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
