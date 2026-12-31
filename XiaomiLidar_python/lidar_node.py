import rclpy
import serial
import math.pi as PI
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

# --- protocol (Neato XV11 family) ---
DEFAULT_PORT = "/dev/ttyS0"
DEFAULT_BAUD = 115200
COMMAND = 0xFA            # packet start byte
INDEX_LO = 0xA0           # first index value (packet 0)
PACKET_LEN = 22           # bytes per packet
N_QUADS = 4               # 4 measurements per packet
INVALID_FLAG = 1 << 7     # byte1 bit7: distance could not be computed
WARNING_FLAG = 1 << 6     # byte1 bit6: weak signal

# --- motor control defaults (ported from kaiaai/LDS) ---
TARGET_RPM = 300.0        # 5 Hz; the LDS02RR needs ~5 rev/s to output data
PID_KP = 3.0e-3
PID_KI = 1.0e-3
PID_KD = 0.0
PID_SAMPLE_MS = 20
PWM_INITIAL_DUTY = 0.5
DEFAULT_PWM_FREQ = 10000  # "several kHz" per the adapter spec

class LidarNode(Node):
    def __init__(self, int: cicle, str: port="/dev/ttyS0", int: ser_baud=DEFAULT_BAUD, pwm_cont):
        super().__init__('lidar_xv11_node')

        self.get_logger().info('init lidar node')
        self.pwm = pwm_cont

        #reading port
        self.get_logger().info('init serial port')
        self.rx_chanel = serial.Serial(port, ser_baud)
        self.bufer = bytearray()
        #frame name
        self.declare_parameter('frame_id', 'xv11_lidar')

        # Configure QoS profile for better real-time performance
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        #create publisher
        self.lidar_pub = self.create_publisher(
                LaserScan, #topic type
                '/scan', #topc name
                qos_profile #qs profile
                )

        # create message
        self.msg = LaserScan()
        self.msg.angle_min 0.0
        self.msg.angle_max = 2*PI
        self.msg.ranges = [0.0] * 360
        self.msg.range_min = 0.06
        self.msg.range_max = 13.0
        self.msg.intensities = [0.0] * 360
        self.msg.header.frame_id = "xv11_lidar"


        #reading cicle
        self.create_timer(0.05, self.timer_callback)
        
    def checksum(self, package) --> bool:
        """XV11 checksum: sum the ten 16-bit little-endian words, fold to 15 bits."""
        chk = 0
        for i in range(0, 20, 2):
            chk = (chk << 1) + (pkt[i] | (pkt[i + 1] << 8))
        checksum = ((chk & 0x7FFF) + (chk >> 15)) & 0x7FFF
        return checksum == (pkt[20] | (pkt[21] << 8))

    def parse_packet(self, pkt):
        """Return (rpm, start_angle, [(angle, dist_m, quality), ...])."""
        start_angle = (pkt[1] - INDEX_LO) * N_QUADS # INDEX_LO first index value of the first packet
        rpm = (pkt[2] | (pkt[3] << 8)) / 64.0
        points = []
        """4 bytes por lectura"""
        for q in range(N_QUADS):
            off = 4 + q * 4
            msb = pkt[off + 1]
            quality = pkt[off + 2] | (pkt[off + 3] << 8)
            """discard invalid or warning meshurements"""
            if msb & (INVALID_FLAG | WARNING_FLAG):
                dist = 0
            else:
                dist = (pkt[off] | ((msb & 0x3F) << 8)) / 1000.0 # convert distance from mm to m
                self.msg.ranges = dist
                self.msg.intensities = 
            # LDS02RR scans clockwise, so the angle is used as-is

            points.append((start_angle + q, dist, quality))
        return rpm, start_angle, points

    def iter_packets(self, bytearray:buf):
        """Yield validated 22-byte packets from a bytearray, consuming what it uses."""
        while True:
            i = buf.find(b"\xFA")
            if i < 0:
                buf.clear()
                return
            if i > 0:
                del buf[:i]
            if len(buf) < PACKET_LEN:
                return
            pkt = bytes(buf[:PACKET_LEN])
            if valid_packet(pkt):
                del buf[:PACKET_LEN]
                yield pkt
            else:
                del buf[:1]   # bad checksum: drop one byte and resync

    def decode_scan(self, port) --> tuple:#, str: port, int: ser_baud):
        ms_rpm =0.0
        start_ang =0.0
        data_chunk = port.read(256)
        if data_chunk:
            self.bufer.extend(chunk)
            for pkt in self.iter_packets(self.bufer):
                ms_rpm, start_ang, _ = self.parse_packet(pkt)
        return ms_rpm, start_ang

                #return self.parse_packet(pkt)
                #
                #for angle, dist, q in data:
                #    if dist:
                #        read.append(angle, dist, q)

    def publish_scan(self, rpm, start_t, points):
        self.angle_increment = (2* PI)/360.0 #rads betwen read (~2° per reading)
        print(f'angle: {points[0]:9d} distance: {points[1]:7d} offset: {points[2]:7d}'
        pub_time = self.get_clock().now()
        self.msg.header.stamp = pub_time.to_msg()
        self.angle_increment = (2* PI)/360.0 #rads betwen read (~2° per reading)
        self.time_increment = 60/(rpm*360.0)
        self.msg.scan_time = (pub_time - start_t).nanoseconds *1e-9

    """Spining Logic"""
    def timer_callback(self):
        # Spining every 0.05 milisecods to read packages

        time_now = self.get_clock().now()
        rpm, start_ang= self.decode_scan(self.rx_chanel)

        self.publish_scan(rpm, time_now)
