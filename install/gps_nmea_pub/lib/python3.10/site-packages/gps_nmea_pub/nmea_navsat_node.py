#!/usr/bin/env python3
import time
import serial
import pynmea2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


class NmeaNavSatNode(Node):
    def __init__(self):
        super().__init__('nmea_navsat_node')

        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('topic', '/fix')
        self.declare_parameter('frame_id', 'gps_link')
        # gga | rmc | both
        self.declare_parameter('publish_from', 'gga')
        # if true, only publish when fix_ok is true
        self.declare_parameter('require_fix', False)

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        self.topic = self.get_parameter('topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_from = str(self.get_parameter('publish_from').value).lower()
        self.require_fix = bool(self.get_parameter('require_fix').value)

        self.pub = self.create_publisher(NavSatFix, self.topic, 10)

        self.ser = None
        self.buf = b''
        self.last_open_attempt = 0.0

        self.last_lat = None
        self.last_lon = None
        self.last_alt = None
        self.fix_ok = False

        self.get_logger().info(
            f"NMEA->NavSatFix port={self.port} baud={self.baud} topic={self.topic} "
            f"publish_from={self.publish_from} require_fix={self.require_fix}"
        )

        # 20 Hz read loop
        self.create_timer(0.05, self.loop)

    def ensure_serial(self):
        if self.ser and self.ser.is_open:
            return True

        now = time.time()
        # throttle reopen attempts
        if now - self.last_open_attempt < 1.0:
            return False
        self.last_open_attempt = now

        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
            self.get_logger().info(f"Opened serial {self.port} @ {self.baud}")
            self.buf = b''
            return True
        except Exception as e:
            self.get_logger().warn(f"Serial open failed ({self.port}): {e}")
            self.ser = None
            return False

    def loop(self):
        if not self.ensure_serial():
            return

        try:
            data = self.ser.read(4096)
        except Exception as e:
            # Some USB-serial stacks throw transient read errors on restarts.
            # Don't flap/reopen; just try again next timer tick.
            self.get_logger().warn(f"Serial read warning: {e}")
            return

        if data:
            self.buf += data

        while b'\n' in self.buf:
            line, self.buf = self.buf.split(b'\n', 1)
            line = line.strip()
            if not line.startswith(b'$'):
                continue

            try:
                msg = pynmea2.parse(line.decode('ascii', errors='ignore'))
            except Exception:
                continue

            st = getattr(msg, 'sentence_type', None) or getattr(msg, 'msg_type', None)

            if st == 'GGA':
                self.fix_ok = str(getattr(msg, 'gps_qual', '0')) != '0'
                if getattr(msg, 'latitude', None) is not None and getattr(msg, 'longitude', None) is not None:
                    self.last_lat = float(msg.latitude)
                    self.last_lon = float(msg.longitude)
                if getattr(msg, 'altitude', None) is not None:
                    try:
                        self.last_alt = float(msg.altitude)
                    except Exception:
                        pass

                if self.publish_from in ('gga', 'both'):
                    self.publish()

            elif st == 'RMC':
                self.fix_ok = getattr(msg, 'status', 'V') == 'A'
                if getattr(msg, 'latitude', None) is not None and getattr(msg, 'longitude', None) is not None:
                    self.last_lat = float(msg.latitude)
                    self.last_lon = float(msg.longitude)

                if self.publish_from in ('rmc', 'both'):
                    self.publish()

    def publish(self):
        if self.last_lat is None or self.last_lon is None:
            return
        if self.require_fix and not self.fix_ok:
            return

        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = self.frame_id

        fix.latitude = self.last_lat
        fix.longitude = self.last_lon
        fix.altitude = self.last_alt if self.last_alt is not None else float('nan')

        fix.status.status = NavSatStatus.STATUS_FIX if self.fix_ok else NavSatStatus.STATUS_NO_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS

        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        fix.position_covariance[0] = -1.0

        self.pub.publish(fix)


def main():
    rclpy.init()
    node = NmeaNavSatNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.ser:
                node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
