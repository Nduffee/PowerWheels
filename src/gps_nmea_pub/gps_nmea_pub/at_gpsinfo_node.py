#!/usr/bin/env python3
import time
import serial

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


def parse_cgpsinfo(resp: str):
    """
    Parses: +CGPSINFO: <lat>,<N/S>,<lon>,<E/W>,<date>,<UTC time>,<alt>,<speed>,<course>
    Lat/Lon are in ddmm.mmmm (lat) and dddmm.mmmm (lon)
    Returns (lat_deg, lon_deg, alt_m) or None if invalid.
    """
    for line in resp.splitlines():
        line = line.strip()
        if line.startswith("+CGPSINFO:"):
            payload = line.split(":", 1)[1].strip()
            parts = [p.strip() for p in payload.split(",")]
            if len(parts) < 8:
                return None
            lat_s, ns, lon_s, ew = parts[0], parts[1], parts[2], parts[3]
            alt_s = parts[6] if len(parts) > 6 else ""
            if not lat_s or not lon_s or ns not in ("N", "S") or ew not in ("E", "W"):
                return None

            # ddmm.mmmm -> degrees
            lat_v = float(lat_s)
            lat_deg = int(lat_v // 100)
            lat_min = lat_v - lat_deg * 100
            lat = lat_deg + lat_min / 60.0
            if ns == "S":
                lat = -lat

            lon_v = float(lon_s)
            lon_deg = int(lon_v // 100)
            lon_min = lon_v - lon_deg * 100
            lon = lon_deg + lon_min / 60.0
            if ew == "W":
                lon = -lon

            alt = None
            try:
                if alt_s:
                    alt = float(alt_s)
            except Exception:
                alt = None

            return (lat, lon, alt)
    return None


class AtGpsInfoNode(Node):
    def __init__(self):
        super().__init__('at_gpsinfo_node')

        self.declare_parameter('port', '/dev/ttyUSB2')   # AT port
        self.declare_parameter('baud', 115200)
        self.declare_parameter('topic', '/fix')
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('rate_hz', 1.0)
        self.declare_parameter('ensure_gps_on', True)

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        self.topic = self.get_parameter('topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.ensure_gps_on = bool(self.get_parameter('ensure_gps_on').value)

        self.pub = self.create_publisher(NavSatFix, self.topic, 10)

        self.ser = serial.Serial(self.port, self.baud, timeout=1)

        if self.ensure_gps_on:
            self._at("AT+CGPS=1,1")

        period = 1.0 / max(self.rate_hz, 0.1)
        self.create_timer(period, self.tick)

        self.get_logger().info(
            f"AT+CGPSINFO -> NavSatFix port={self.port} baud={self.baud} topic={self.topic} rate={self.rate_hz}Hz"
        )

    def _at(self, cmd: str, wait=0.2) -> str:
        self.ser.reset_input_buffer()
        self.ser.write((cmd + "\r").encode())
        time.sleep(wait)
        out = self.ser.read(self.ser.in_waiting or 512).decode(errors='ignore')
        return out

    def tick(self):
        try:
            resp = self._at("AT+CGPSINFO", wait=0.25)
            parsed = parse_cgpsinfo(resp)
            if not parsed:
                return

            lat, lon, alt = parsed

            fix = NavSatFix()
            fix.header.stamp = self.get_clock().now().to_msg()
            fix.header.frame_id = self.frame_id

            fix.latitude = float(lat)
            fix.longitude = float(lon)
            fix.altitude = float(alt) if alt is not None else float('nan')

            fix.status.status = NavSatStatus.STATUS_FIX
            fix.status.service = NavSatStatus.SERVICE_GPS

            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            fix.position_covariance[0] = -1.0

            self.pub.publish(fix)

        except Exception as e:
            self.get_logger().warn(f"tick error: {e}")


def main():
    rclpy.init()
    node = AtGpsInfoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
