#!/usr/bin/env python3
"""
turtleA_catch_turtleB.py
------------------------
Dynamic closed-loop pursuit simulation with wall avoidance and proper stop condition.

- turtleB moves randomly but avoids hitting walls.
- turtleA waits a few seconds, then starts chasing turtleB.
- Both avoid walls.
- When turtleA catches turtleB, both stop permanently.
"""

import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from turtlesim.srv import SetPen
from std_srvs.srv import Empty


def wrap_to_pi(a):
    """Normalize angle to [-pi, pi] for stable angular control."""
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


class TurtleCatchWithAvoidance(Node):
    """Main node controlling both turtles with feedback, wall avoidance, and delayed chase."""

    def __init__(self):
        super().__init__('turtleA_catch_turtleB')

        # ---------------- PARAMETERS ----------------
        self.declare_parameter('world_size', 11.0)
        self.declare_parameter('margin', 0.6)
        self.declare_parameter('rand_speed', 1.5)
        self.declare_parameter('rand_period', 1/20)
        self.declare_parameter('catch_distance', 0.4)
        self.declare_parameter('k_rho', 0.8)
        self.declare_parameter('k_alpha', 2.0)
        self.declare_parameter('v_max', 1.8)
        self.declare_parameter('w_max', 3.0)
        self.declare_parameter('chase_delay', 3.0)

        # ---------------- STATE VARIABLES ----------------
        self.poseA = None
        self.poseB = None
        self.chase_active = False      # turtleA will start later
        self.turtleB_active = True     # random walk active flag
        self.chase_finished = False    # both stop once caught

        # Read parameters
        self.world_size = float(self.get_parameter('world_size').value)
        self.margin = float(self.get_parameter('margin').value)
        self.rand_speed = float(self.get_parameter('rand_speed').value)
        self.rand_period = float(self.get_parameter('rand_period').value)
        self.catch_distance = float(self.get_parameter('catch_distance').value)
        self.k_rho = float(self.get_parameter('k_rho').value)
        self.k_alpha = float(self.get_parameter('k_alpha').value)
        self.v_max = float(self.get_parameter('v_max').value)
        self.w_max = float(self.get_parameter('w_max').value)
        self.chase_delay = float(self.get_parameter('chase_delay').value)

        # ---------------- ROS INTERFACES ----------------
        # Subscribers
        self.create_subscription(Pose, '/turtle1/pose', self._poseA_cb, 10)
        self.create_subscription(Pose, '/turtleB/pose', self._poseB_cb, 10)

        # Publishers
        self.pubA = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.pubB = self.create_publisher(Twist, '/turtleB/cmd_vel', 10)

        # Services
        self.penB_cli = self.create_client(SetPen, '/turtleB/set_pen')
        self.clear_cli = self.create_client(Empty, '/clear')
        self._setup_turtleB_appearance()

        # Timers
        self.timer_B = self.create_timer(self.rand_period, self._control_B)
        self.timer_A = self.create_timer(1.0 / 30.0, self._control_A)
        self.create_timer(self.chase_delay, self._activate_chase)

        self.get_logger().info("🐢 TurtleB moves first; TurtleA will start chasing after delay.")

    # ---------------- INITIAL SETUP ----------------
    def _setup_turtleB_appearance(self):
        """Color turtleB red and clear screen."""
        if self.clear_cli.wait_for_service(timeout_sec=2.0):
            self.clear_cli.call_async(Empty.Request())

        if self.penB_cli.wait_for_service(timeout_sec=2.0):
            pen = SetPen.Request()
            pen.r, pen.g, pen.b = 255, 0, 0  # red
            pen.width = 3
            pen.off = 0
            self.penB_cli.call_async(pen)
            self.get_logger().info("turtleB pen set to red.")

    # ---------------- CALLBACKS ----------------
    def _poseA_cb(self, msg: Pose):
        self.poseA = msg

    def _poseB_cb(self, msg: Pose):
        self.poseB = msg

    # ---------------- ACTIVATE CHASE ----------------
    def _activate_chase(self):
        """Enable chase after a short delay."""
        if not self.chase_active:
            self.chase_active = True
            self.get_logger().info("🚀 TurtleA is now starting the chase!")

    # ---------------- TURTLE B CONTROL ----------------
    def _control_B(self):
        """Random motion for turtleB with wall avoidance."""
        if not self.turtleB_active or self.chase_finished:
            # stop if deactivated or caught
            self.pubB.publish(Twist())
            return

        if self.poseB is None:
            return

        twist = Twist()
        twist.linear.x = random.uniform(0.5, self.rand_speed)
        twist.angular.z = random.uniform(-2.0, 2.0)

        # Wall avoidance
        x, y = self.poseB.x, self.poseB.y
        if x < self.margin:
            twist.angular.z = abs(twist.angular.z)
            twist.linear.x = 1.0
        elif x > self.world_size - self.margin:
            twist.angular.z = -abs(twist.angular.z)
            twist.linear.x = 1.0
        if y < self.margin:
            twist.angular.z = abs(twist.angular.z)
            twist.linear.x = 1.0
        elif y > self.world_size - self.margin:
            twist.angular.z = -abs(twist.angular.z)
            twist.linear.x = 1.0

        self.pubB.publish(twist)
        self.get_logger().info(
            f"[B] x={x:.2f}, y={y:.2f} move v={twist.linear.x:.2f}, w={twist.angular.z:.2f}",
            throttle_duration_sec=1.0
        )

    # ---------------- TURTLE A CONTROL ----------------
    def _control_A(self):
        """Closed-loop control for turtleA to chase turtleB while avoiding walls."""
        if not self.chase_active or self.chase_finished:
            self.pubA.publish(Twist())
            return

        if self.poseA is None or self.poseB is None:
            return

        xA, yA, thA = self.poseA.x, self.poseA.y, self.poseA.theta
        xB, yB = self.poseB.x, self.poseB.y

        # --- TODO 1: Compute tracking errors (feedback) ---
        # Hint:
        #   dx, dy = difference between turtleB and turtleA
        #   rho = distance between them
        #   alpha = angle difference between target direction and turtleA heading
        # Use math.hypot(dx, dy) and wrap_to_pi(math.atan2(dy, dx) - thA)
        # ------------------------------------------------
        # dx, dy = ???
        # rho = ???
        # alpha = ???
        # ------------------------------------------------

        # --- TODO 2: Apply the closed-loop control law ---
        # Hint:
        #   v controls forward speed (proportional to distance)
        #   w controls turning rate (proportional to heading error)
        #   v = self.k_rho * rho
        #   w = self.k_alpha * alpha
        # ------------------------------------------------
        # v = ???
        # w = ???
        # ------------------------------------------------

        # --- Wall avoidance for turtleA ---
        if xA < self.margin:
            w = abs(w) + 1.5
        elif xA > self.world_size - self.margin:
            w = -abs(w) - 1.5
        if yA < self.margin:
            w = abs(w) + 1.5
        elif yA > self.world_size - self.margin:
            w = -abs(w) - 1.5

        # --- Saturation ---
        v = max(min(v, self.v_max), -self.v_max)
        w = max(min(w, self.w_max), -self.w_max)

        # --- TODO 3: Publish the control signal ---
        # Hint: use Twist() message and assign v, w
        # cmd.linear.x = v
        # cmd.angular.z = w
        # ------------------------------------------------
        # twist = Twist()
        # twist.linear.x = ???
        # twist.angular.z = ???
        # self.pubA.publish(twist)
        # ------------------------------------------------

        # --- Catch condition ---
        if rho < self.catch_distance:
            self.get_logger().info("🎯 TurtleA caught TurtleB! Stopping both turtles.")
            self.pubA.publish(Twist())
            self.pubB.publish(Twist())
            self.chase_finished = True
            self.turtleB_active = False

            # Stop future random motion
            self.timer_B.cancel()
            self.get_logger().info("🐢 TurtleB random movement stopped permanently.")


def main():
    rclpy.init()
    node = TurtleCatchWithAvoidance()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
