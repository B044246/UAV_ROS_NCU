import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Float64

class MotorBridge(Node):
    def __init__(self):
        super().__init__('motor_bridge')
        # 訂閱 C++ 小腦發出的陣列
        self.sub = self.create_subscription(Float64MultiArray, '/velocity_controller/commands', self.callback, 10)
        # 發布獨立的推力訊號給 4 顆 Gazebo 馬達
        self.pub0 = self.create_publisher(Float64, '/quadrotor/rotor_0_joint/cmd_thrust', 10)
        self.pub1 = self.create_publisher(Float64, '/quadrotor/rotor_1_joint/cmd_thrust', 10)
        self.pub2 = self.create_publisher(Float64, '/quadrotor/rotor_2_joint/cmd_thrust', 10)
        self.pub3 = self.create_publisher(Float64, '/quadrotor/rotor_3_joint/cmd_thrust', 10)
        self.get_logger().info("馬達物理升力橋接器已啟動！")

    def callback(self, msg):
        if len(msg.data) >= 4:
            m0, m1, m2, m3 = Float64(), Float64(), Float64(), Float64()
            m0.data = msg.data[0]
            m1.data = msg.data[1]
            m2.data = msg.data[2]
            m3.data = msg.data[3]
            self.pub0.publish(m0)
            self.pub1.publish(m1)
            self.pub2.publish(m2)
            self.pub3.publish(m3)

def main(args=None):
    rclpy.init(args=args)
    node = MotorBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()






import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Float64

class MotorBridge(Node):
    def __init__(self):
        super().__init__('motor_bridge')
        # 接收 C++ 小腦算出的 4 顆馬達數值陣列
        self.sub = self.create_subscription(Float64MultiArray, '/velocity_controller/commands', self.callback, 10)
        
        # 對齊 Gazebo 推進器頻道
        self.pub0 = self.create_publisher(Float64, '/cmd_thrust_rotor_0', 10)
        self.pub1 = self.create_publisher(Float64, '/cmd_thrust_rotor_1', 10)
        self.pub2 = self.create_publisher(Float64, '/cmd_thrust_rotor_2', 10)
        self.pub3 = self.create_publisher(Float64, '/cmd_thrust_rotor_3', 10)
        self.get_logger().info("馬達物理升力橋接器已啟動，開始轉換推力！")

    def callback(self, msg):
        if len(msg.data) >= 4:
            # 推力乘數：如果後續測試發現轉速夠但飛不起來，可以調高這裡的倍率
            thrust_multiplier = 1.0 
            
            m0, m1, m2, m3 = Float64(), Float64(), Float64(), Float64()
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
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()