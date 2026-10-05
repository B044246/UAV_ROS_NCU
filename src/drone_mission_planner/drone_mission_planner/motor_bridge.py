import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Float64


class MotorBridge(Node):
    def __init__(self):
        super().__init__('motor_bridge')
        # 訂閱 C++ 底層控制器發出的馬達轉速/推力陣列
        self.sub = self.create_subscription(
            Float64MultiArray,
            '/velocity_controller/commands',
            self.callback,
            10
        )

        # 發布獨立的推力訊號至 Gazebo 推進器頻道
        self.pub0 = self.create_publisher(Float64, '/quadrotor/cmd_thrust_rotor_0', 10)
        self.pub1 = self.create_publisher(Float64, '/quadrotor/cmd_thrust_rotor_1', 10)
        self.pub2 = self.create_publisher(Float64, '/quadrotor/cmd_thrust_rotor_2', 10)
        self.pub3 = self.create_publisher(Float64, '/quadrotor/cmd_thrust_rotor_3', 10)
        self.get_logger().info("馬達物理升力橋接器已啟動，開始轉換推力至 Gazebo！")

    def callback(self, msg):
        if len(msg.data) >= 4:
            thrust_multiplier = 1.0

            m0 = Float64()
            m1 = Float64()
            m2 = Float64()
            m3 = Float64()

            m0.data = msg.data[0] * thrust_multiplier
            m1.data = msg.data[1] * thrust_multiplier
            m2.data = msg.data[2] * thrust_multiplier
            m3.data = msg.data[3] * thrust_multiplier

            self.pub0.publish(m0)
            self.pub1.publish(m1)
            self.pub2.publish(m2)
            self.pub3.publish(m3)


def main(args=None):
    rclpy.init(args=args)
    node = MotorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()