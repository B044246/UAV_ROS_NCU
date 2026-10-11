import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
import math


class MissionPlanner(Node):
    """
    UAV 任務導航、外環串級控制器與空間感知避障邊界約束系統
    
    核心功能：
    1. 空間感知系統 (Spatial Perception)：
       - 以軟體演算法模擬 6 方位 (前、後、左、右、頂、底) 空間距離感測器。
       - 設定虛擬空間邊界立方體 (Virtual 3D Bounding Box)。
       - 提供柔性邊界排斥場 (Soft Boundary Repulsion)，防止無人機衝出限定範圍。
    2. 自主邊界巡航與鍵盤微調模式：
       - 支援自主在邊界內循序巡航 (Autonomous Bounded Patrol)。
       - 鍵盤遙控手動打舵時受空間感測防護，抵達邊界自動煞車懸停。
    3. 地面起飛狀態機 (Ground Takeoff State Machine)：
       - 離地前強制鎖定水平姿態 (0.0°)，徹底杜絕地面摩擦力引發的翻車。
    4. 姿態角變化率平滑器 (Slew Rate Limiter)：
       - 防止目標俯仰/滾轉指令階躍跳變，消除內環抽搐與高頻自激震盪。
    """

    def __init__(self):
        super().__init__('mission_planner')

        # 1. 建立發布器：傳送姿態與推力訊號給 C++ 底層控制器 (100Hz)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_attitude', 10)

        # 2. 建立空間感測器發布器：發布 6 方位距離資訊給 HUD 儀表板與其他節點
        self.sensor_pub = self.create_publisher(Float64MultiArray, '/drone/spatial_sensors', 10)

        # 3. 訂閱 Gazebo 里程計：獲取當前真實 3D 空間位置 (x, y, z)、速度 (vx, vy, vz) 與姿態
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # 4. 訂閱鍵盤遙控指令 (/teleop_cmd)
        self.teleop_sub = self.create_subscription(
            Twist, '/teleop_cmd', self.teleop_callback, 10)

        # === 狀態變數 (當前實際狀態) ===
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_vz = 0.0
        self.current_yaw = 0.0
        self.has_odom = False

        # === 控制目標 (Target Setpoints) ===
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = 2.0         # 預設起飛定高 2.0 公尺
        self.target_yaw_rate = 0.0
        self.target_vx_body = 0.0   # 機體前進速度指令 (m/s)
        self.target_vy_body = 0.0   # 機體側向速度指令 (m/s)

        # 自動定點鎖定狀態標記
        self.position_locked = False
        self.was_moving = False

        # === 空間邊界設定 (Software Spatial Geofence Bounding Box) ===
        # 嚴格由程式邏輯感知與限制，不使用 Gazebo 實體碰撞牆壁
        self.bound_x = [-4.0, 4.0]  # X 軸安全邊界 (m)
        self.bound_y = [-4.0, 4.0]  # Y 軸安全邊界 (m)
        self.bound_z = [0.35, 6.0]  # Z 軸安全高度 (m)
        self.safety_margin = 0.5    # 邊界感測預警與柔性排斥煞車緩衝區 (m)

        # 6 方位感測器即時測距值 [d_front, d_back, d_left, d_right, d_top, d_bottom]
        self.spatial_distances = [2.0, 2.0, 2.0, 2.0, 0.8, 2.0]

        # === 自主巡航模式 (Autonomous Bounded Patrol Mode) ===
        self.patrol_mode = False
        self.patrol_waypoints = [
            (1.2, 1.2, 1.8),
            (-1.2, 1.2, 2.2),
            (-1.2, -1.2, 1.8),
            (1.2, -1.2, 2.2),
            (0.0, 0.0, 2.0)
        ]
        self.current_wp_idx = 0

        # === 物理參數與極限常數 ===
        self.mass = 0.70                 # 機身總重 0.70 kg
        self.gravity = 9.80665           # 重力加速度 9.81 m/s^2
        self.hover_thrust = self.mass * self.gravity  # 理論懸停推力 ≈ 6.86 N
        self.max_tilt_angle = math.radians(12.0)      # 最大傾斜角限制 12 度 (平穩不劇烈翻動)
        self.max_velocity = 1.2                       # 最大限制平移速度 (m/s)

        # === 姿態指令平滑狀態 (Slew Rate Limiter) ===
        self.cmd_pitch_smoothed = 0.0
        self.cmd_roll_smoothed = 0.0

        # === 控制器增益參數 (Control Gains) ===
        # 1. 外環位置 P 控制器
        self.kp_pos_xy = 1.0

        # 2. 中環速度 PID 控制器
        self.kp_vel_xy = 1.4
        self.ki_vel_xy = 0.08
        self.kd_vel_xy = 0.20
        self.prev_err_vx = 0.0
        self.prev_err_vy = 0.0

        # 速度積分項與抗積分飽和累加器
        self.integral_vx = 0.0
        self.integral_vy = 0.0
        self.integral_limit = 1.2  # 積分限制 (m/s^2)

        # 3. 垂直定高 PID 控制器
        self.kp_z = 5.5
        self.kd_z = 3.0
        self.ki_z = 0.6
        self.integral_z = 0.0

        # === 控制主迴圈 (50Hz 定時器，週期 dt = 0.02s) ===
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info(
            f"🚀 UAV 空間感知外環導航控制器已啟動！(50Hz, 總重 {self.mass}kg, 安全空間 [±{self.bound_x[1]}m, ±{self.bound_y[1]}m])"
        )

    def teleop_callback(self, msg: Twist):
        """
        接收上層鍵盤遙控指令：
        - msg.linear.x : 機體前方目標速度 (m/s)
        - msg.linear.y : 機體左方目標速度 (m/s)
        - msg.linear.z : 目標絕對高度 (m)
        - msg.angular.z: 目標偏航角速度 (rad/s)
        - msg.angular.y: 巡航模式切換 (1.0 = 開啟巡航, 0.0 = 手動速度控制)
        """
        self.target_vx_body = float(msg.linear.x)
        self.target_vy_body = float(msg.linear.y)

        if msg.linear.z > 0.1:
            self.target_z = float(max(self.bound_z[0], min(self.bound_z[1], msg.linear.z)))

        self.target_yaw_rate = float(msg.angular.z)

        # 檢查巡航模式切換旗標
        if msg.angular.y > 0.5:
            self.patrol_mode = True
        elif msg.angular.y < -0.5:
            self.patrol_mode = False

    def odom_callback(self, msg: Odometry):
        """
        解析 Gazebo /odom 真實里程計資訊，萃取空間座標、世界速度與機頭航向 (Yaw)
        """
        pos = msg.pose.pose.position
        self.current_x = pos.x
        self.current_y = pos.y
        self.current_z = pos.z

        # 線速度一階低通濾波 (Low-Pass Filter) 抑制雜訊
        alpha = 0.5
        raw_vx = msg.twist.twist.linear.x
        raw_vy = msg.twist.twist.linear.y
        raw_vz = msg.twist.twist.linear.z

        if not self.has_odom:
            self.current_vx = raw_vx
            self.current_vy = raw_vy
            self.current_vz = raw_vz
            self.target_x = self.current_x
            self.target_y = self.current_y
            self.position_locked = True
            self.has_odom = True
        else:
            self.current_vx = alpha * raw_vx + (1.0 - alpha) * self.current_vx
            self.current_vy = alpha * raw_vy + (1.0 - alpha) * self.current_vy
            self.current_vz = alpha * raw_vz + (1.0 - alpha) * self.current_vz

        # 從四元數萃取機頭航向角 Yaw (ψ)
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    def update_spatial_perception(self):
        """
        軟體空間感知系統：計算機體與 6 方位虛擬環境邊界的即時距離
        """
        d_front  = max(0.0, self.bound_x[1] - self.current_x)
        d_back   = max(0.0, self.current_x - self.bound_x[0])
        d_left   = max(0.0, self.bound_y[1] - self.current_y)
        d_right  = max(0.0, self.current_y - self.bound_y[0])
        d_top    = max(0.0, self.bound_z[1] - self.current_z)
        d_bottom = max(0.0, self.current_z - self.bound_z[0])

        self.spatial_distances = [d_front, d_back, d_left, d_right, d_top, d_bottom]

        # 發布感測數據供儀表板呈現
        sensor_msg = Float64MultiArray()
        sensor_msg.data = [float(d) for d in self.spatial_distances]
        self.sensor_pub.publish(sensor_msg)

    def control_loop(self):
        """
        50Hz 核心控制迴圈：空間感測保護 -> 外環位置 -> 中環速度 -> 姿態反解 -> 輸出平滑
        """
        cmd_msg = Twist()

        if not self.has_odom:
            cmd_msg.linear.z = 0.0
            self.cmd_pub.publish(cmd_msg)
            return

        # -------------------------------------------------------------
        # 步驟 0：更新空間感知感測器與邊界限制
        # -------------------------------------------------------------
        self.update_spatial_perception()
        d_front, d_back, d_left, d_right, d_top, d_bottom = self.spatial_distances

        # -------------------------------------------------------------
        # 步驟 1：地面起飛狀態機 (Ground Takeoff Handling)
        # -------------------------------------------------------------
        # 若無人機在地面 (< 0.15m)，禁止任何傾斜姿態，以防地面摩擦力打滑翻車！
        if self.current_z < 0.15:
            self.target_x = self.current_x
            self.target_y = self.current_y
            self.integral_vx = 0.0
            self.integral_vy = 0.0
            self.cmd_pitch_smoothed = 0.0
            self.cmd_roll_smoothed = 0.0

            # 垂直平穩給推起飛
            cmd_msg.linear.z = float(self.hover_thrust + 1.5) # 提供 8.36 N 溫和升力
            cmd_msg.angular.x = 0.0
            cmd_msg.angular.y = 0.0
            cmd_msg.angular.z = 0.0
            self.cmd_pub.publish(cmd_msg)
            return

        # -------------------------------------------------------------
        # 步驟 2：自主邊界巡航 vs 鍵盤速度導航決策
        # -------------------------------------------------------------
        cos_yaw = math.cos(self.current_yaw)
        sin_yaw = math.sin(self.current_yaw)

        speed_cmd = math.hypot(self.target_vx_body, self.target_vy_body)

        if self.patrol_mode:
            # === 自主空間巡航模式 (Autonomous Bounded Patrol) ===
            wp = self.patrol_waypoints[self.current_wp_idx]
            self.target_x, self.target_y, self.target_z = wp

            # 到達當前航點 (距離 < 0.35m) 則切換至下一個航點
            dist_to_wp = math.hypot(self.target_x - self.current_x, self.target_y - self.current_y)
            if dist_to_wp < 0.35:
                self.current_wp_idx = (self.current_wp_idx + 1) % len(self.patrol_waypoints)

            # 外環位置 P 控制器計算目標世界速度
            err_pos_x = self.target_x - self.current_x
            err_pos_y = self.target_y - self.current_y
            vx_desired_world = max(-self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_x))
            vy_desired_world = max(-self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_y))

        elif speed_cmd > 0.05:
            # === 鍵盤打舵機動飛行 (MANEUVERING) ===
            v_cmd_world_x = self.target_vx_body * cos_yaw - self.target_vy_body * sin_yaw
            v_cmd_world_y = self.target_vx_body * sin_yaw + self.target_vy_body * cos_yaw

            # 邊界軟體防撞排斥場 (Software Boundary Repulsion & Soft Braking)
            # 若前方接近邊界 (< 0.5m)，強制限制正向速度，使機體自動於邊界前減速懸停
            if d_front < self.safety_margin and v_cmd_world_x > 0.0:
                v_cmd_world_x *= (d_front / self.safety_margin)
            if d_back < self.safety_margin and v_cmd_world_x < 0.0:
                v_cmd_world_x *= (d_back / self.safety_margin)
            if d_left < self.safety_margin and v_cmd_world_y > 0.0:
                v_cmd_world_y *= (d_left / self.safety_margin)
            if d_right < self.safety_margin and v_cmd_world_y < 0.0:
                v_cmd_world_y *= (d_right / self.safety_margin)

            vx_desired_world = v_cmd_world_x
            vy_desired_world = v_cmd_world_y

            self.target_x = self.current_x
            self.target_y = self.current_y
            self.was_moving = True
            self.position_locked = False
        else:
            # === 鬆手自動煞車與定點懸停 (AUTO-BRAKE & POSITION HOLD) ===
            if self.was_moving:
                # 限制鎖定座標嚴格處於邊界內
                self.target_x = max(self.bound_x[0] + 0.3, min(self.bound_x[1] - 0.3, self.current_x))
                self.target_y = max(self.bound_y[0] + 0.3, min(self.bound_y[1] - 0.3, self.current_y))
                self.was_moving = False
                self.position_locked = True
                self.integral_vx = 0.0
                self.integral_vy = 0.0

            err_pos_x = self.target_x - self.current_x
            err_pos_y = self.target_y - self.current_y
            vx_desired_world = max(-self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_x))
            vy_desired_world = max(-self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_y))

        # -------------------------------------------------------------
        # 步驟 3：中環速度 PID 控制器 (Velocity Middle Loop) -> 期望加速度
        # -------------------------------------------------------------
        err_vel_x = vx_desired_world - self.current_vx
        err_vel_y = vy_desired_world - self.current_vy

        # 積分累加與抗飽和限制
        self.integral_vx += err_vel_x * self.dt
        self.integral_vy += err_vel_y * self.dt
        self.integral_vx = max(-self.integral_limit, min(self.integral_limit, self.integral_vx))
        self.integral_vy = max(-self.integral_limit, min(self.integral_limit, self.integral_vy))

        # 速度誤差數值微分項 (True Derivative on Error)
        d_err_vx = (err_vel_x - self.prev_err_vx) / self.dt
        d_err_vy = (err_vel_y - self.prev_err_vy) / self.dt
        self.prev_err_vx = err_vel_x
        self.prev_err_vy = err_vel_y

        a_des_world_x = (self.kp_vel_xy * err_vel_x) + (self.ki_vel_xy * self.integral_vx) + (self.kd_vel_xy * d_err_vx)
        a_des_world_y = (self.kp_vel_xy * err_vel_y) + (self.ki_vel_xy * self.integral_vy) + (self.kd_vel_xy * d_err_vy)

        # 限制加速度輸出，防止過衝激發震盪
        a_max = 2.0
        a_des_world_x = max(-a_max, min(a_max, a_des_world_x))
        a_des_world_y = max(-a_max, min(a_max, a_des_world_y))

        # -------------------------------------------------------------
        # 步驟 4：期望加速度投影至機體坐標系 (World Acc -> Body Acc)
        # -------------------------------------------------------------
        a_des_body_x =  a_des_world_x * cos_yaw + a_des_world_y * sin_yaw
        a_des_body_y = -a_des_world_x * sin_yaw + a_des_world_y * cos_yaw

        # -------------------------------------------------------------
        # 步驟 5：反解目標姿態角 (Pitch & Roll) 與變化率平滑 (Slew Rate Limiter)
        # -------------------------------------------------------------
        raw_pitch = math.atan2(a_des_body_x, self.gravity)
        raw_roll  = math.atan2(-a_des_body_y, self.gravity)

        clamped_pitch = max(-self.max_tilt_angle, min(self.max_tilt_angle, raw_pitch))
        clamped_roll  = max(-self.max_tilt_angle, min(self.max_tilt_angle, raw_roll))

        # 姿態角斜率限制 (每步 0.02s 最多改變 0.8度，徹底消除階躍震盪)
        max_angle_step = math.radians(40.0) * self.dt
        delta_pitch = max(-max_angle_step, min(max_angle_step, clamped_pitch - self.cmd_pitch_smoothed))
        delta_roll  = max(-max_angle_step, min(max_angle_step, clamped_roll - self.cmd_roll_smoothed))

        self.cmd_pitch_smoothed += delta_pitch
        self.cmd_roll_smoothed += delta_roll

        # -------------------------------------------------------------
        # 步驟 6：垂直高度 PID 控制器與傾角推力補償
        # -------------------------------------------------------------
        # 嚴格約束目標高度在安全天花板與地板之間
        self.target_z = max(self.bound_z[0] + 0.1, min(self.bound_z[1] - 0.1, self.target_z))
        err_z = self.target_z - self.current_z

        self.integral_z += err_z * self.dt
        self.integral_z = max(-1.0, min(1.0, self.integral_z))

        base_thrust = self.hover_thrust + (self.kp_z * err_z) + (self.ki_z * self.integral_z) - (self.kd_z * self.current_vz)

        # 溫和的傾角推力補償 (Tilt Compensation)
        tilt_factor = math.cos(self.cmd_pitch_smoothed) * math.cos(self.cmd_roll_smoothed)
        tilt_factor = max(0.85, tilt_factor) # 限制補償倍率不超過 1.18x，防止推力發散衝高
        compensated_thrust = base_thrust / tilt_factor

        # 限制總推力安全範圍 (3.0N ~ 11.0N)
        final_thrust = max(3.0, min(11.0, compensated_thrust))

        # -------------------------------------------------------------
        # 步驟 7：打包發布給底層 C++ 100Hz 姿態控制器
        # -------------------------------------------------------------
        cmd_msg.linear.z = float(final_thrust)
        cmd_msg.angular.x = float(self.cmd_roll_smoothed)
        cmd_msg.angular.y = float(self.cmd_pitch_smoothed)
        cmd_msg.angular.z = float(self.target_yaw_rate)

        self.cmd_pub.publish(cmd_msg)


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