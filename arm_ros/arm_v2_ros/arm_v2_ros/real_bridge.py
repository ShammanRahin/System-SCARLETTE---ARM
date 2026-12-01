"""/arm/joint_state (from the ESP32) -> /real/joint_states (shows the real arm as an orange ghost in RViz)."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray

FAULTS = {1: "J1 fault (blocked / wrong way)", 2: "J2 fault (not converging)", 4: "J1 sensor not readable", 8: "J2 sensor not readable"}


class RealBridge(Node):
    def __init__(self):
        super().__init__("real_bridge")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(JointState, "/real/joint_states", 10)
        self.create_subscription(Float32MultiArray, "/arm/joint_state", self.cb, qos)
        self.last_fault = 0

    def cb(self, m):
        if len(m.data) < 7:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ["J1", "J2", "J3", "J4", "J5", "J6"]
        js.position = [math.radians(float(v)) for v in m.data[:6]]
        self.pub.publish(js)
        fault = int(m.data[7]) if len(m.data) > 7 else 0
        if fault != self.last_fault:
            self.last_fault = fault
            if fault:
                self.get_logger().warn("ESP32 reports: " + ", ".join(t for b, t in FAULTS.items() if fault & b))
            else:
                self.get_logger().info("ESP32 faults cleared")


def main():
    rclpy.init()
    n = RealBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()
