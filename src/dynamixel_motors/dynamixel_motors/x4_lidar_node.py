#!/usr/bin/env python3
"""x4_lidar_node.py — YDLIDAR X4 driver for ROS 2  v5.0
FIXES:
  - qty read from byte[3] (was byte[2] in broken v4.0 → always 0)
  - Revolution detection: last_lsa > 270 AND fsa < 90 (reliable 0-cross)
  - destroy_node uses ser.dtr=False not setDTR()
  - rclpy double-shutdown removed
"""
import math, struct, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial

HEADER    = b'\xAA\x55'
CMD_START = b'\xA5\x20'
CMD_STOP  = b'\xA5\x65'
BAUD      = 128000
SLOTS     = 530
R_MIN     = 0.12
R_MAX     = 10.0

class X4LidarNode(Node):
    def __init__(self):
        super().__init__('x4_lidar_node')
        self.declare_parameter('port',      '/dev/ydlidar')
        self.declare_parameter('frame_id',  'laser_frame')
        self.declare_parameter('frequency', 7.0)
        self.declare_parameter('inverted',  False)

        port          = self.get_parameter('port').value
        self.frame_id = self.get_parameter('frame_id').value
        self.freq     = self.get_parameter('frequency').value
        self.inverted = self.get_parameter('inverted').value

        self.ser = serial.Serial()
        self.ser.port     = port
        self.ser.baudrate = BAUD
        self.ser.timeout  = 0.05
        self.ser.dtr      = False
        self.ser.open()
        time.sleep(0.5)
        self.ser.dtr = True
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.ser.write(CMD_START)
        time.sleep(0.2)
        self.get_logger().info(f'X4 LiDAR started on {port}')

        self.buf      = b''
        self.pts      = []
        self.last_lsa = None
        self.pkt_n    = 0

        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_timer(0.01, self._read_cb)   # 100 Hz drain

    def _read_cb(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
            self._drain()
        except serial.SerialException as e:
            self.get_logger().error(f'Serial: {e}')

    def _drain(self):
        while True:
            idx = self.buf.find(HEADER)
            if idx == -1:
                self.buf = self.buf[-1:] if self.buf else b''
                return
            if idx > 0:
                self.buf = self.buf[idx:]
            if len(self.buf) < 10:
                return
            qty     = self.buf[3]          # byte[3] = sample count
            pkt_len = 10 + qty * 2
            if len(self.buf) < pkt_len:
                return
            pkt      = self.buf[:pkt_len]
            self.buf = self.buf[pkt_len:]
            self._process(pkt, qty)

    def _process(self, pkt, qty):
        if qty < 2:
            return
        fsa_deg = (struct.unpack_from('<H', pkt, 4)[0] >> 1) / 64.0
        lsa_deg = (struct.unpack_from('<H', pkt, 6)[0] >> 1) / 64.0

        self.pkt_n += 1
        if self.pkt_n <= 5 or self.pkt_n % 50 == 0:
            self.get_logger().info(
                f'[PKT #{self.pkt_n}]  fsa={fsa_deg:.1f}  lsa={lsa_deg:.1f}'
                f'  qty={qty}  buf_pts={len(self.pts)}')

        # Revolution boundary: scanner crossed 360->0
        if self.pts and fsa_deg > 270.0 and lsa_deg < 90.0:
            self._publish()
            self.pts = []

        self.last_lsa = lsa_deg

        diff = lsa_deg - fsa_deg
        if diff < 0:
            diff += 360.0
        step = diff / (qty - 1) if qty > 1 else 0.0

        for i in range(qty):
            ang  = math.radians(fsa_deg + i * step)
            dist = struct.unpack_from('<H', pkt, 10 + i * 2)[0] / 4000.0
            self.pts.append((ang, dist))

    def _publish(self):
        if len(self.pts) < 10:
            return
        self.pts.sort(key=lambda p: p[0])
        inc    = (2.0 * math.pi) / SLOTS
        ranges = [float('inf')] * SLOTS
        for ang, dist in self.pts:
            idx = int((ang % (2 * math.pi)) / inc)
            idx = max(0, min(idx, SLOTS - 1))
            if R_MIN <= dist <= R_MAX and dist < ranges[idx]:
                ranges[idx] = dist
        if self.inverted:
            ranges = list(reversed(ranges))
        msg = LaserScan()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min       = 0.0
        msg.angle_max       = 2.0 * math.pi
        msg.angle_increment = inc
        msg.time_increment  = (1.0 / self.freq) / SLOTS
        msg.scan_time       = 1.0 / self.freq
        msg.range_min       = R_MIN
        msg.range_max       = R_MAX
        msg.ranges          = ranges
        msg.intensities     = []
        self.pub.publish(msg)
        valid = sum(1 for r in ranges if r < float('inf'))
        self.get_logger().info(f'[SCAN] published  pts={len(self.pts)}  valid={valid}')

    def destroy_node(self):
        try:
            self.ser.write(CMD_STOP)
            time.sleep(0.1)
            self.ser.dtr = False
            self.ser.close()
        except Exception:
            pass
        self.get_logger().info('X4 LiDAR stopped.')
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = X4LidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
