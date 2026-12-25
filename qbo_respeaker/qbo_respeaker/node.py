"""ROS 2 publication of acoustic observations with USB recovery."""
import math

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Bool
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from qbo_msgs.msg import SoundDirection
import usb.core
import usb.util

from .logging_adapter import log_ros_message
from .session import ReSpeakerSession, ros_azimuth_rad


def find_respeaker():
    devices = list(usb.core.find(find_all=True, idVendor=0x2886, idProduct=0x001a))
    if len(devices) != 1:
        raise RuntimeError(f'Expected one ReSpeaker, found {len(devices)}')
    return devices[0]


class ReSpeakerNode(Node):
    def __init__(self):
        super().__init__('qbo_respeaker')
        for name, value in (
            ('polling_rate_hz', 10.0), ('reconnect_interval_s', 2.0),
            ('startup_settle_s', 2.0), ('led_check_interval_s', 2.0),
            ('doa_offset_deg', 90.0), ('doa_clockwise', True),
            ('frame_id', 'respeaker_link'),
        ):
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        rate = float(self.get_parameter('polling_rate_hz').value)
        if not 0 < rate <= 10:
            raise ValueError('Invalid polling rate')
        self.offset = float(self.get_parameter('doa_offset_deg').value)
        self.clockwise = self.get_parameter('doa_clockwise').value
        self.frame = self.get_parameter('frame_id').value
        if not math.isfinite(self.offset) or not self.frame:
            raise ValueError('Invalid acoustic frame configuration')
        self.pub = self.create_publisher(SoundDirection, '~/doa', 10)
        self.vad_pub = self.create_publisher(Bool, '~/vad', 10)
        self.mute_pub = self.create_publisher(Bool, '~/mute', 10)
        self.diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.session = ReSpeakerSession(
            find_respeaker, usb.util.dispose_resources,
            log=self._log,
            reconnect_interval_s=float(self.get_parameter('reconnect_interval_s').value),
            startup_settle_s=float(self.get_parameter('startup_settle_s').value),
            led_check_interval_s=float(self.get_parameter('led_check_interval_s').value),
        )
        self.create_timer(1.0 / rate, self.poll)
        self.create_timer(1.0, self.diagnostics)
        self.get_logger().info('ReSpeaker controller V0.2.2 started')

    def _log(self, level, message):
        log_ros_message(self.get_logger(), level, message)

    def publish(self, angle=None, vad=False):
        session = self.session
        msg = SoundDirection()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.connected = session.connected
        msg.mute_known = session.mute_known
        msg.muted = session.muted
        msg.vad = bool(vad and session.mute_known and not session.muted)
        msg.valid = bool(msg.connected and session.state == 'ready'
                         and session.dark and msg.vad and angle is not None)
        msg.raw_azimuth_deg = float(angle) if angle is not None else math.nan
        msg.azimuth_rad = (ros_azimuth_rad(angle, self.offset, self.clockwise)
                           if msg.valid else math.nan)
        self.pub.publish(msg)
        self.vad_pub.publish(Bool(data=msg.vad))
        self.mute_pub.publish(Bool(data=not session.mute_known or session.muted))

    def poll(self):
        self.publish(*self.session.poll())

    def diagnostics(self):
        u = self.session
        s = DiagnosticStatus()
        s.name = 'qbo_respeaker: USB'
        s.hardware_id = '2886:001a'
        s.level = DiagnosticStatus.ERROR if not u.connected else (
            DiagnosticStatus.OK if u.state == 'ready' and u.dark
            else DiagnosticStatus.WARN)
        s.message = u.error
        age = ('unknown' if u.last_led_check is None
               else f'{u.clock() - u.last_led_check:.3f}')
        s.values = [KeyValue(key=k, value=str(v)) for k, v in (
            ('firmware', u.version), ('connected', u.connected),
            ('mute_known', u.mute_known), ('muted', u.muted),
            ('led_off_confirmed', u.dark),
            ('led_effect', u.led_effect if u.led_effect is not None else 'unknown'),
            ('led_check_age_s', age), ('state', u.state),
            ('connection_attempts', u.attempts), ('connections', u.connections),
            ('reconnections', u.reconnects), ('failures', u.failures),
            ('led_corrections', u.led_corrections), ('doa_samples', u.samples),
            ('vad_samples', u.vad_samples), ('last_usb_error', u.last_usb_error),
            ('logging_failures', u.logging_failures),
            ('last_logging_error', u.last_logging_error))]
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
            node.session.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
