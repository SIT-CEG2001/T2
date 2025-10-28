#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose


def clamp(x, lo, hi):
    """Helper function to clamp value x within [lo, hi]."""
    return max(lo, min(hi, x))


def wrap_to_pi(a):
    """Wrap an angle to the range [-pi, pi]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


class TurtleASquareEnclose(Node):
    """
    This node demonstrates closed-loop control:
    - The controller continuously measures the current pose (feedback)
      of turtleA and adjusts its velocity to minimize error toward
      the desired waypoint (next corner of the square).
    - The square path encloses turtleB.
    """

    def __init__(self):
        super().__init__('turtleA_enclose_turtleB')

        # --- Parameters (tunable control gains) ---
        self.declare_parameter('side_len', 3.0)   # side of the square
        self.declare_parameter('margin', 0.5)     # distance from turtleB center
        self.declare_parameter('k_rho', 1.0)      # distance gain
        self.declare_parameter('k_alpha', 3.0)    # angular gain
        self.declare_parameter('v_max', 1.5)
        self.declare_parameter('w_max', 3.0)
        self.declare_parameter('tolerance', 0.2)

        self.side_len = float(self.get_parameter('side_len').value)
        self.margin = float(self.get_parameter('margin').value)
        self.k_rho = float(self.get_parameter('k_rho').value)
        self.k_alpha = float(self.get_parameter('k_alpha').value)
        self.v_max = float(self.get_parameter('v_max').value)
        self.w_max = float(self.get_parameter('w_max').value)
        self.tol = float(self.get_parameter('tolerance').value)

        # --- State variables ---
        self.poseA = None
        self.poseB = None
        self.waypoints = []     # list of (x, y) corners of square
        self.current_wp = 0     # current target corner index
        self.ready = False

        # --- ROS interfaces ---
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_subscription(Pose, '/turtle1/pose', self._poseA_cb, 10)
        self.create_subscription(Pose, '/turtleB/pose', self._poseB_cb, 10)
        self.timer = self.create_timer(1.0 / 30.0, self._control_step)

    # ---------------- CALLBACKS ---------------- #
    def _poseA_cb(self, msg: Pose):
        self.poseA = msg

    def _poseB_cb(self, msg: Pose):
        """Once we know turtleB's position, build the square around it."""
        if self.poseB is None:
            self.poseB = msg
            self._build_square()
        else:
            self.poseB = msg  # update continuously (optional)

    # ---------------- CONTROL LOGIC ---------------- #
    def _build_square(self):
        """Build four corners of a square enclosing turtleB."""
        cx, cy = self.poseB.x, self.poseB.y
        half = (self.side_len / 2.0) + self.margin
        self.waypoints = [
            (cx - half, cy - half),
            (cx + half, cy - half),
            (cx + half, cy + half),
            (cx - half, cy + half),
        ]
        self.current_wp = 0
        self.ready = True
        self.get_logger().info(f"Square built around turtleB at ({cx:.2f}, {cy:.2f})")

    def _control_step(self):
        """
        Core closed-loop control function.
        - Runs every 1/30s.
        - Reads turtleA's pose (feedback).
        - Computes error to current waypoint.
        - Adjusts velocities to reduce error (control law).
        """
        if not self.ready or self.poseA is None:
            return

        # --- Get current waypoint target ---
        gx, gy = self.waypoints[self.current_wp]
        x, y, th = self.poseA.x, self.poseA.y, self.poseA.theta

        # --- TODO 1: Compute control errors ---
        # Hint: dx, dy are the differences in x and y between the goal and current position.
        # Then, compute:
        #   rho   -> distance to the waypoint
        #   alpha -> heading error (difference in angle between target direction and turtle heading)
        # Use math.hypot(dx, dy) and math.atan2(dy, dx)
        # (Refer back to turtleA_to_turtleB code for example.)
        # ------------------------------------------------
        # dx, dy = ???
        # rho = ???
        # alpha = ???
        # ------------------------------------------------

        # --- TODO 2: Closed-loop control law (feedback controller) ---
        # Hint: Use gain k_rho to tune v, and k_alpha to tune w
        # v = k_rho * rho
        # w = k_alpha * alpha
        # ------------------------------------------------
        # v = ???
        # w = ???
        # ------------------------------------------------

        # --- Saturate velocities (actuator limits) ---
        v = clamp(v, -self.v_max, self.v_max)
        w = clamp(w, -self.w_max, self.w_max)

        # --- TODO 3: Publish control command ---
        # Hint: use cmd.linear.x = v and cmd.angular.z = w,
        # then publish with self.cmd_pub.publish(cmd)
        # ------------------------------------------------
        # cmd = Twist()
        # cmd.linear.x = ???
        # cmd.angular.z = ???
        # self.cmd_pub.publish(cmd)
        # ------------------------------------------------

        # --- Check arrival at waypoint ---
        if rho < self.tol:
            self.current_wp = (self.current_wp + 1) % len(self.waypoints)
            next_wp = self.waypoints[self.current_wp]
            self.get_logger().info(
                f"Reached corner, next waypoint: ({next_wp[0]:.2f},{next_wp[1]:.2f})"
            )


def main():
    rclpy.init()
    node = TurtleASquareEnclose()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
