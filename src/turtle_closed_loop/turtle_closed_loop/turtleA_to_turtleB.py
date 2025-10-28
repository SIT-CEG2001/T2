import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose


def wrap_to_pi(a):
    """Normalize angle to [-pi, pi]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


class TurtleAChase(Node):
    """Closed-loop controller: turtleA to turtleB."""
    def __init__(self):
        super().__init__('turtleA_to_turtleB')

        # Control parameters
        self.declare_parameter('k_rho', 0.8)
        self.declare_parameter('k_alpha', 2.0)
        self.declare_parameter('v_max', 1.5)
        self.declare_parameter('w_max', 3.0)
        self.declare_parameter('catch_distance', 0.3)

        self.k_rho = float(self.get_parameter('k_rho').value)
        self.k_alpha = float(self.get_parameter('k_alpha').value)
        self.v_max = float(self.get_parameter('v_max').value)
        self.w_max = float(self.get_parameter('w_max').value)
        self.catch_dist = float(self.get_parameter('catch_distance').value)

        # State
        self.turtleA_pose = None
        self.turtleB_pose = None

        # Topics
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_subscription(Pose, '/turtle1/pose', self._turtleA_cb, 10)
        self.create_subscription(Pose, '/turtleB/pose', self._turtleB_cb, 10)

        self.timer = self.create_timer(1.0/30.0, self._control_step)  # 30 Hz

    def _turtleA_cb(self, msg: Pose):
        self.turtleA_pose = msg

    def _turtleB_cb(self, msg: Pose):
        self.turtleB_pose = msg

    def _control_step(self):
        """Closed-loop pursuit control."""
        if self.turtleA_pose is None or self.turtleB_pose is None:
            return

        # Get positions
        x, y, th = self.turtleA_pose.x, self.turtleA_pose.y, self.turtleA_pose.theta
        gx, gy = self.turtleB_pose.x, self.turtleB_pose.y

        dx, dy = gx - x, gy - y
        rho = math.hypot(dx, dy)
        alpha = wrap_to_pi(math.atan2(dy, dx) - th)

        msg = Twist()

        if rho < self.catch_dist:
            self.get_logger().info("🎯 TurtleA caught TurtleB! Stopping.")
            self.cmd_pub.publish(Twist())  # Stop
            return

        # P-control for velocity
        v = self.k_rho * rho
        w = self.k_alpha * alpha

        # Saturate velocities
        v = max(min(v, self.v_max), -self.v_max)
        w = max(min(w, self.w_max), -self.w_max)

        msg.linear.x = v
        msg.angular.z = w
        self.cmd_pub.publish(msg)

        # Log occasionally
        self.get_logger().info(
            f"A=({x:.2f},{y:.2f})  B=({gx:.2f},{gy:.2f})  dist={rho:.2f}",
            throttle_duration_sec=0.5,
        )


def main():
    rclpy.init()
    node = TurtleAChase()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
