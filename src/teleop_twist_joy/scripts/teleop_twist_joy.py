#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy


class TeleopTwistJoy(Node):
    def __init__(self) -> None:
        super().__init__("teleop_twist_joy_node")

        self.max_speed = float(self.declare_parameter("max_speed", 0.1).value)
        self.max_turn = float(self.declare_parameter("max_turn", 0.1).value)

        self.axis_linear_x = int(self.declare_parameter("axis_linear_x", 1).value)
        self.axis_angular_z = int(self.declare_parameter("axis_angular_z", 2).value)

        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.joy_sub = self.create_subscription(Joy, "joy", self.joy_callback, 10)

    @staticmethod
    def _axis_value(msg: Joy, axis_index: int) -> float:
        if axis_index < 0 or axis_index >= len(msg.axes):
            return 0.0
        return float(msg.axes[axis_index])

    def _scaled(self, msg: Joy, axis_index: int, scale: float) -> float:
        return self._axis_value(msg, axis_index) * scale

    def joy_callback(self, msg: Joy) -> None:
        cmd = Twist()
        cmd.linear.x = self._scaled(msg, self.axis_linear_x, self.max_speed)
        cmd.angular.z = self._scaled(msg, self.axis_angular_z, self.max_turn)

        self.cmd_vel_pub.publish(cmd)
        
def main(args=None) -> None:
    rclpy.init(args=args)
    node = TeleopTwistJoy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
