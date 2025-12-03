from turtlesim.srv import TeleportAbsolute
import rclpy
from rclpy.node import Node
import sys


class MoveTurtle(Node):

    def __init__(self):
        super().__init__('move_turtle_logic1')
        self.cli = self.create_client(TeleportAbsolute, '/turtle1/teleport_absolute')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req = TeleportAbsolute.Request()

    def send_request(self, a, b):
        self.req.x = a
        self.req.y = b
        return self.cli.call_async(self.req)


def main():
    rclpy.init()

    move_turtle = MoveTurtle()
    future = move_turtle.send_request(float(sys.argv[1]), float(sys.argv[2]))
    rclpy.spin_until_future_complete(move_turtle, future)
    

    move_turtle.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()