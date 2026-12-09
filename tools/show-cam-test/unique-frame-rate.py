import rclpy, zlib, time
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

TOPIC = '/camera_1/image_raw'

class Check(Node):
    def __init__(self):
        super().__init__('image_crc_check')
        self.last_crc = None
        self.count = 0
        self.t0 = time.monotonic()
        
        _qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_ALL,
            # depth=1,
        )
        self.create_subscription(Image, TOPIC, self.cb, _qos)

    def cb(self, msg):
        crc = zlib.crc32(bytes(msg.data))
        if crc != self.last_crc:
            self.count += 1
            now = time.monotonic()
            dt = now - self.t0
            if dt >= 2.0:
                print(f'unique_frame_rate={self.count/dt:.2f} Hz crc={crc:08x}')
                self.count = 0
                self.t0 = now
            self.last_crc = crc

rclpy.init()
node = Check()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
