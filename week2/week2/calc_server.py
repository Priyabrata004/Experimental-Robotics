from tutorial_interfaces.srv import Calc

import rclpy
from rclpy.node import Node


class CalcService(Node):

    def __init__(self):
        super().__init__('calc_service_server')
        self.srv = self.create_service(Calc, 'calc_service', self.call_callback)

    def call_callback(self, request, response):
        response.add = request.a + request.b
        response.sub = request.a - request.b
        response.mul = request.a * request.b
        response.div = request.a / request.b
        self.get_logger().info('Incoming request\na: %.2f b: %.2f' % (request.a, request.b))

        return response


def main():
    rclpy.init()

    calc_service = CalcService()

    rclpy.spin(calc_service)

    rclpy.shutdown()


if __name__ == '__main__':
    main()