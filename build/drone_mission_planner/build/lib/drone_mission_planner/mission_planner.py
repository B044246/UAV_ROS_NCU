import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class MissionPlanner(Node):
    def __init__(self):
        super().__init__('mission_planner')
        # 建立發布器，準備傳送控制訊號給 C++ 底層
        self.cmd_pub = self.create_publisher(Twist, '/cmd_attitude', 10)
        
        # 建立一個計時器，每 0.1 秒 (10Hz) 呼叫一次 timer_callback
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info("Python 導航大腦已啟動，開始發送持續起飛指令！")

    def timer_callback(self):
        msg = Twist()
        # Z 軸線性數值我們用來當作「總推力 (Thrust)」
        # 設定為 15.0 (大於重力 9.81 才能升空)
        msg.linear.z = 15.0 
        
        # 設定姿態角 (Euler Angles)
        msg.angular.x = 0.0  # 滾轉 Roll
        msg.angular.y = 0.0  # 俯仰 Pitch
        msg.angular.z = 0.0  # 偏航 Yaw
        
        # 發送訊號
        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MissionPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()