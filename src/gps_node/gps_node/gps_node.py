#!/usr/bin/env python3
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

def nmea_degmin_to_decimal(value: str, hemi: str) -> float:
    # value: lat=ddmm.mmmmm, lon=dddmm.mmmmm
    v = float(value)
    deg = int(v // 100)
    minutes = v - deg * 100
    dec = deg + minutes / 60.0
    if hemi in ("S", "W"):
        dec = -dec
    return dec

class GpsNode(Node):
    def __init__(self):
        super().__init__("gps_node")

        # Simple params
        self.declare_parameter("port", "/dev/ttyUSB3")   # AT port
        self.declare_parameter("baud", 115200)
        self.declare_parameter("topic", "/gps_topic")

        port = self.get_parameter("port").value
        baud = int(self.get_parameter("baud").value)
        topic = self.get_parameter("topic").value

        self.pub = self.create_publisher(NavSatFix, topic, 10)
        self.ser = serial.Serial(port, baudrate=baud, timeout=1)

        # Poll GPS once per second
        self.timer = self.create_timer(1.0, self.tick)

        self.get_logger().info(f"Publishing NavSatFix on {topic} from {port} @ {baud}")

    def tick(self):
        try:
            # Ask SIM7600X for fix
            self.ser.write(b"AT+CGPSINFO\r")
            line = self.ser.readline().decode(errors="ignore").strip()

            # Sometimes first read is blank; read a couple lines to catch +CGPSINFO
            if "+CGPSINFO:" not in line:
                for _ in range(5):
                    line = self.ser.readline().decode(errors="ignore").strip()
                    if "+CGPSINFO:" in line:
                        break

            if "+CGPSINFO:" not in line:
                return

            payload = line.split(":", 1)[1].strip()
            parts = [p.strip() for p in payload.split(",")]

            # Expect: lat,N,lon,W,date,utc,alt,speed,course
            if len(parts) < 9:
                return

            lat_s, lat_h, lon_s, lon_h = parts[0], parts[1], parts[2], parts[3]
            alt_s = parts[6]

            # No fix if lat/lon empty
            if lat_s == "" or lon_s == "":
                return

            lat = nmea_degmin_to_decimal(lat_s, lat_h)
            lon = nmea_degmin_to_decimal(lon_s, lon_h)
            alt = float(alt_s) if alt_s else float("nan")

            msg = NavSatFix()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "gps"

            msg.status.status = NavSatStatus.STATUS_FIX
            msg.status.service = NavSatStatus.SERVICE_GPS

            msg.latitude = lat
            msg.longitude = lon
            msg.altitude = alt
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

            self.pub.publish(msg)

        except Exception as e:
            self.get_logger().warn(str(e))

def main():
    rclpy.init()
    node = GpsNode()
    try:
        rclpy.spin(node)
    finally:
        try:
            node.ser.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()

