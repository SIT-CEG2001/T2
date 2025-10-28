import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn, SetPen, TeleportAbsolute
from std_srvs.srv import Empty


class TurtleBSpawner(Node):
    def __init__(self):
        super().__init__('turtleB_spawner')

        # Parameters (students can override via launch/CLI)
        self.declare_parameter('turtleB_x', 8.0)
        self.declare_parameter('turtleB_y', 8.0)
        self.declare_parameter('turtleA_start_x', 2.0)
        self.declare_parameter('turtleA_start_y', 2.0)
        self.declare_parameter('teleport_start', True)

        self.tb_x = float(self.get_parameter('turtleB_x').value)
        self.tb_y = float(self.get_parameter('turtleB_y').value)
        self.ta_x = float(self.get_parameter('turtleA_start_x').value)
        self.ta_y = float(self.get_parameter('turtleA_start_y').value)
        self.teleport_start = bool(self.get_parameter('teleport_start').value)

        # Services
        self.spawn_cli = self.create_client(Spawn, '/spawn')
        self.pen_cli   = self.create_client(SetPen, '/turtleB/set_pen')
        self.tp_cli    = self.create_client(TeleportAbsolute, '/turtle1/teleport_absolute')
        self.clear_cli = self.create_client(Empty, '/clear')

        for cli, name in [(self.spawn_cli,'/spawn'), (self.clear_cli,'/clear')]:
            if not cli.wait_for_service(timeout_sec=5.0):
                self.get_logger().error(f'Service {name} not available. Is turtlesim_node running?')

        # Clear the background
        self.clear_cli.call_async(Empty.Request())

        # Spawn turtleB
        req = Spawn.Request()
        req.x = float(self.tb_x)
        req.y = float(self.tb_y)
        req.theta = 0.0
        req.name = 'turtleB'
        future = self.spawn_cli.call_async(req)
        future.add_done_callback(self._after_spawn)

    def _after_spawn(self, fut):
        try:
            name = fut.result().name
            self.get_logger().info(f"Spawned '{name}' at ({self.tb_x:.2f},{self.tb_y:.2f}).")
        except Exception as e:
            self.get_logger().error(f'Failed to spawn turtleB: {e}')
            return

        # Color turtleB’s pen (blue)
        if self.pen_cli.wait_for_service(timeout_sec=2.0):
            pen_req = SetPen.Request()
            pen_req.r, pen_req.g, pen_req.b = 0, 0, 255
            pen_req.width = 5
            pen_req.off = 0
            self.pen_cli.call_async(pen_req)

        # Optionally teleport turtleA to start
        if self.teleport_start and self.tp_cli.wait_for_service(timeout_sec=2.0):
            tp_req = TeleportAbsolute.Request()
            tp_req.x = float(self.ta_x)
            tp_req.y = float(self.ta_y)
            tp_req.theta = 0.0
            self.tp_cli.call_async(tp_req)


def main():
    rclpy.init()
    node = TurtleBSpawner()
    rclpy.spin_once(node, timeout_sec=2.0)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
