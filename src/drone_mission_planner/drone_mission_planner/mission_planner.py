import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from nav_msgs.msg import Odometry

class MissionPlanner(Node):
    def __init__(self):
        super().__init__('mission_planner')
        # 建立發布器，準備傳送控制訊號給 C++ 底層
        self.cmd_pub = self.create_publisher(Twist, '/cmd_attitude', 10)
        
        # 訂閱真實里程計獲取無人機高度與垂直速度
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # 訂閱來自鍵盤控制的指令
        self.teleop_sub = self.create_subscription(
            Twist, '/teleop_cmd', self.teleop_callback, 10)
        
        self.current_z = 0.0
        self.current_vz = 0.0
        self.target_z = 2.0  # 目標起飛並懸停於 2.0 公尺
        self.has_odom = False

        self.target_roll = 0.0
        self.target_pitch = 0.0
        self.target_yaw_rate = 0.0
        
        # 建立一個計時器，每 0.05 秒 (20Hz) 呼叫一次 timer_callback
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info("Python 導航大腦已啟動，目標高度: 2.0 公尺！支援鍵盤操控")

    def teleop_callback(self, msg):
        # 根據 teleop 改變目標姿態與高度
        # msg.linear.x 控制俯仰 (前後)
        self.target_pitch = float(msg.linear.x)
        # msg.linear.y 控制滾轉 (左右)
        self.target_roll = float(msg.linear.y)
        # msg.linear.z 設定目標高度 (若 > 0.1 則更新目標高度)
        if msg.linear.z > 0.1:
            self.target_z = float(msg.linear.z)
        # 限制合理高度範圍 (0.3m ~ 10.0m)
        self.target_z = max(0.3, min(10.0, self.target_z))
        # msg.angular.z 控制偏航角速度
        self.target_yaw_rate = float(msg.angular.z)

    def odom_callback(self, msg):
        self.has_odom = True
        self.current_z = msg.pose.pose.position.z
        
        # 垂直速度加上一階低通濾波 (Low-Pass Filter)，未來銜接真實感測器時可降低高頻雜訊
        alpha = 0.7
        raw_vz = msg.twist.twist.linear.z
        self.current_vz = alpha * raw_vz + (1.0 - alpha) * self.current_vz

    def timer_callback(self):
        msg = Twist()
        # 機身總重約 11.77 N (質量 1.2 kg)
        hover_thrust = 11.77
        
        if not self.has_odom:
            # 尚未收到里程計前維持地面待機 (推力為 0)
            msg.linear.z = 0.0
        else:
            # 高度 PD 控制器 (P=5.0, D=3.5) 實現平穩起飛並精準懸停於目標高度
            z_err = self.target_z - self.current_z
            thrust = hover_thrust + (5.0 * z_err) - (3.5 * self.current_vz)
            # 限制推力範圍 (8.0N ~ 16.0N)，平穩升空不超調
            msg.linear.z = float(max(8.0, min(16.0, thrust)))
        
        # 設定目標姿態角 (保持水平懸停，或依據鍵盤輸入)
        msg.angular.x = float(self.target_roll)  # 滾轉 Roll
        msg.angular.y = float(self.target_pitch) # 俯仰 Pitch
        msg.angular.z = float(self.target_yaw_rate) # 偏航 Yaw Rate
        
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