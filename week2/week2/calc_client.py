import sys

from tutorial_interfaces.srv import Calc
import rclpy
from rclpy.node import Node


class CalcClientAsync(Node):

    def __init__(self):
        super().__init__('calc_client_async')
        self.cli = self.create_client(Calc, 'calc_service')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req = Calc.Request()

    def send_request(self, a, b):
        self.req.a = a
        self.req.b = b
        return self.cli.call_async(self.req)


def main():
    rclpy.init()

    calc_client = CalcClientAsync()
    future = calc_client.send_request(float(sys.argv[1]), float(sys.argv[2]))
    rclpy.spin_until_future_complete(calc_client, future)
    response = future.result()
    calc_client.get_logger().info(
        'Result of addition: for %.2f + %.2f = %.2f' %
        (float(sys.argv[1]), float(sys.argv[2]), response.add))
    calc_client.get_logger().info(
        'Result of subtraction: for %.2f - %.2f = %.2f' %
        (float(sys.argv[1]), float(sys.argv[2]), response.sub))
    calc_client.get_logger().info(
        'Result of multiplication: for %.2f * %.2f = %.2f' %
        (float(sys.argv[1]), float(sys.argv[2]), response.mul))
    calc_client.get_logger().info(
        'Result of division: for %.2f / %.2f = %.2f' %
        (float(sys.argv[1]), float(sys.argv[2]), response.div))

    calc_client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()