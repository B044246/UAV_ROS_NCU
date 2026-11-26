from enum import Enum
import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, Float64MultiArray, String


class FlightState(Enum):
    """工業級標準 8 態無人機任務有限狀態機 (Finite State Machine)."""

    STANDBY = 'STANDBY'       # 0. 地面待命 / 等待里程計連線
    TAKEOFF = 'TAKEOFF'       # 1. 平滑斜坡軌跡升空 (Smooth Ramp Climb)
    HOVER = 'HOVER'           # 2. 3D 定點定高與航向鎖定懸停
    MANUAL = 'MANUAL'         # 3. 鍵盤/遙控速度向量機動飛行
    PATROL = 'PATROL'         # 4. 空間邊界多航點自主巡航
    RTH = 'RTH'               # 5. 一鍵自主返航 (Return-To-Home)
    LANDING = 'LANDING'       # 6. 垂直平滑減速降落與觸地自動斷電
    EMERGENCY = 'EMERGENCY'   # 7. 里程計中斷看門狗保護 / 緊急水平緩降與超時斷電


class MissionPlanner(Node):
    """
    UAV 任務導航、8 態有限狀態機 (FSM)、外環串級控制器、空間感知避障與雙軌導航系統.

    核心功能：
    1. 標準 8 態有限狀態機 (FlightState FSM)：
       - 徹底取代散落布林旗標，嚴格管理 STANDBY / TAKEOFF / HOVER / MANUAL /
         PATROL / RTH / LANDING / EMERGENCY 狀態轉換與積分器無縫重置。
    2. 平滑起飛高度軌跡生成器 (Smooth Takeoff Trajectory Generator)：
       - 以連續斜坡參考軌跡 z_ref(t) 取代傳統階躍硬給推，
         消除離地瞬間 (z=0.15m) 的推力暴衝與高度過衝。
    3. 真實世界坐標系解耦 (True World Frame Decoupling)：
       - 將里程計 (base_link) 的機體線速度嚴格轉換至世界坐標系 (World ENU Frame)，
         徹底消除因偏航角 (Yaw) 旋轉引起的橢圓進動、90度交叉耦合與週期性波動問題。
    4. 中環速度 PID 測量值微分 (D-on-M + PT1 低通濾波) 與條件抗積分飽和：
       - 對實際測量速度取負微分並經 10Hz PT1 濾波，
         徹底消除鍵盤打舵或航點切換時的「微分衝擊 (Derivative Kick)」。
    5. 雙軌導航指令發布 (Dual-Track Command Output)：
       - 依據 `control_mode` ('dual' / 'auto' / 'attitude' / 'velocity') 發送
         `/cmd_attitude` (供 C++ 200Hz 姿態內環控制器與 HUD 推力/目標姿態遙測) 與
         `/cmd_vel` (供 翔大 H7V1 / ArkLab HJ743 實體飛控 GUIDED 速度閉環)。
    6. 空間感知系統 (Spatial Perception & Geofence) 與里程計看門狗保護 (Odom Watchdog Failsafe)。
    """

    def __init__(self):
        super().__init__('mission_planner')

        # 宣告可配置參數
        self.declare_parameter('takeoff_altitude', 2.0)
        self.declare_parameter('takeoff_climb_rate', 1.2)
        self.declare_parameter('landing_descend_rate', 0.5)
        self.declare_parameter('odom_timeout_sec', 1.0)
        self.declare_parameter('emergency_max_descent_sec', 5.0)
        self.declare_parameter('control_mode', 'dual')  # 'dual', 'attitude', 'velocity'
        self.declare_parameter('auto_yaw_lookahead', True)
        self.declare_parameter('l1_lookahead_dist', 0.90)
        self.declare_parameter('wind_integral_retention', 0.85)
        self.declare_parameter('mass', 0.22)
        self.declare_parameter('min_thrust', 0.6)
        self.declare_parameter('max_thrust', 8.0)
        self.declare_parameter('require_ekf_healthy', False)
        self.declare_parameter('fence_radius', 4.0)
        self.declare_parameter('fence_alt_max', 6.0)

        self.default_takeoff_z = float(self.get_parameter('takeoff_altitude').value)
        self.takeoff_climb_rate = float(self.get_parameter('takeoff_climb_rate').value)
        self.landing_descend_rate = float(self.get_parameter('landing_descend_rate').value)
        self.odom_timeout_sec = float(self.get_parameter('odom_timeout_sec').value)
        self.emergency_max_descent_sec = float(
            self.get_parameter('emergency_max_descent_sec').value
        )
        self.control_mode = str(self.get_parameter('control_mode').value).strip().lower()
        self.auto_yaw_lookahead = bool(self.get_parameter('auto_yaw_lookahead').value)
        self.l1_lookahead_dist = float(self.get_parameter('l1_lookahead_dist').value)
        self.wind_integral_retention = float(self.get_parameter('wind_integral_retention').value)
        self.mass = max(0.10, float(self.get_parameter('mass').value))
        self.min_thrust = max(0.0, float(self.get_parameter('min_thrust').value))
        self.max_thrust = float(self.get_parameter('max_thrust').value)
        self.require_ekf_healthy = bool(self.get_parameter('require_ekf_healthy').value)
        init_fence_r = max(1.0, float(self.get_parameter('fence_radius').value))
        init_fence_z = max(1.5, float(self.get_parameter('fence_alt_max').value))

        self.add_on_set_parameters_callback(self._on_parameter_change)

        # 1. 雙軌發布器：姿態推力指令 (/cmd_attitude) 與 3D 世界速度指令 (/cmd_vel)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_attitude', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 2. 狀態機、空間感測器與導航指標發布器
        self.state_pub = self.create_publisher(String, '/drone/flight_state', 10)
        self.sensor_pub = self.create_publisher(Float64MultiArray, '/drone/spatial_sensors', 10)
        self.nav_metrics_pub = self.create_publisher(Float64MultiArray, '/drone/nav_metrics', 10)
        self.arm_pub = self.create_publisher(Bool, '/ardupilot/cmd_arm', 10)

        # 3. 訂閱 Gazebo / 實機里程計 (/odom)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # 4. 訂閱鍵盤遙控指令、線上自適應學習懸停推力與 EKF3 健康度
        self.teleop_sub = self.create_subscription(
            Twist, '/teleop_cmd', self.teleop_callback, 10)
        self.hover_learn_sub = self.create_subscription(
            Float64, '/ardupilot/learned_hover_thrust', self.learned_hover_callback, 10)
        self.ekf_sub = self.create_subscription(
            Bool, '/ardupilot/ekf_healthy', self.ekf_health_callback, 10)
        self.armed_sub = self.create_subscription(
            Bool, '/ardupilot/armed_state', self.armed_state_callback, 10)
        self.goto_sub = self.create_subscription(
            PoseStamped, '/drone/goto_pose', self.goto_pose_callback, 10)
        self.waypoints_sub = self.create_subscription(
            Float64MultiArray, '/drone/patrol_waypoints', self.patrol_waypoints_callback, 10)

        # === 有限狀態機 (FSM State) ===
        self.state = FlightState.STANDBY
        self.emergency_start_time = 0.0
        self.emergency_disarmed = False
        self.ekf_healthy = not self.require_ekf_healthy
        self.is_armed = True
        self._prev_armed_msg = None
        self._arm_cmd_grace_until = 0.0

        # === 當前實際狀態 (World ENU Frame) ===
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.current_vx = 0.0  # 世界系 World X 速度 (m/s)
        self.current_vy = 0.0  # 世界系 World Y 速度 (m/s)
        self.current_vz = 0.0  # 世界系 World Z 速度 (m/s)
        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.deriv_vx_filt = 0.0
        self.deriv_vy_filt = 0.0
        self.current_yaw = 0.0
        self.has_odom = False
        self.last_odom_time = 0.0

        # === 控制目標與 L1 航段導航狀態 (Target Setpoints & Segment State) ===
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = self.default_takeoff_z  # 預設起飛定高 2.0 公尺
        self.seg_start_x = 0.0                  # L1 航段起點 X (m)
        self.seg_start_y = 0.0                  # L1 航段起點 Y (m)
        self.cross_track_error = 0.0            # 橫向偏航距誤差 XTE (m)
        self.dist_to_target = 0.0               # 距離目標航點直線距離 (m)
        self.z_ref = 0.50                       # 平滑高度參考軌跡狀態 (m)
        self.target_yaw = 0.0                   # 閉環鎖定目標航向角 (rad)
        self.target_yaw_rate_input = 0.0
        self.target_vx_body = 0.0               # 機體前進速度指令 (m/s)
        self.target_vy_body = 0.0               # 機體側向速度指令 (m/s)

        # 起飛點 (Home Position)
        self.home_x = 0.0
        self.home_y = 0.0
        self.home_z = self.default_takeoff_z

        # 相容性旗標與鎖定標記
        self.position_locked = False
        self.was_moving = False
        self.patrol_mode = False
        self.rth_mode = False
        self._pending_goto_after_takeoff = None

        # === 空間邊界設定 (Software Spatial Geofence Bounding Box) ===
        self.bound_x = [-init_fence_r, init_fence_r]  # X 軸安全邊界 (m)
        self.bound_y = [-init_fence_r, init_fence_r]  # Y 軸安全邊界 (m)
        self.bound_z = [0.35, init_fence_z]           # Z 軸安全高度 (m)
        self.safety_margin = 0.6                      # 邊界感測預警與柔性排斥煞車緩衝區 (m)

        # 6 方位感測器即時測距值 [d_front, d_back, d_left, d_right, d_top, d_bottom]
        self.spatial_distances = [4.0, 4.0, 4.0, 4.0, 4.0, 2.0]

        # === 自主巡航航點清單 ===
        self.patrol_waypoints = [
            (2.5, 2.5, 2.0),
            (-2.5, 2.5, 2.5),
            (-2.5, -2.5, 2.0),
            (2.5, -2.5, 2.5),
            (0.0, 0.0, 2.0),
        ]
        self.current_wp_idx = 0

        # === 物理參數與極限常數 (支援透過參數動態配置翔大 H7V1 實機質量與最大推力) ===
        self.gravity = 9.80665                                # 重力加速度 9.81 m/s^2
        self.nominal_hover_thrust = self.mass * self.gravity  # 標稱懸停推力 (0.22kg ≈ 2.16N)
        self.hover_thrust = self.nominal_hover_thrust         # 線上自適應學習懸停推力 (N)
        if self.mass > 0.75 and self.max_thrust <= 11.0:
            self.max_thrust = round(1.60 * self.nominal_hover_thrust, 2)
        if self.min_thrust >= self.nominal_hover_thrust:
            self.min_thrust = round(0.30 * self.nominal_hover_thrust, 2)
        self.max_tilt_angle = math.radians(12.0)      # 最大傾斜角限制 12 度
        self.max_velocity = 1.2                       # 最大限制平移速度 (m/s)

        # === 姿態指令平滑狀態 (Slew Rate Limiter) ===
        self.cmd_pitch_smoothed = 0.0
        self.cmd_roll_smoothed = 0.0

        # === 控制器增益參數 (Control Gains) ===
        # 1. 外環位置 P 控制器
        self.kp_pos_xy = 1.0

        # 2. 中環速度 PID 控制器 (含 PT1 測量值微分濾波與條件抗飽和)
        self.kp_vel_xy = 1.4
        self.ki_vel_xy = 0.08
        self.kd_vel_xy = 0.20
        self.vel_fltd_hz = 10.0
        self.prev_err_vx = 0.0
        self.prev_err_vy = 0.0

        # 速度積分項與抗積分飽和累加器 (兼任定常風場干擾觀測補償器)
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
            f'🚀 UAV 8-態 FSM + L1 航跡導引雙軌控制器已啟動！(50Hz, 模式={self.control_mode}, '
            f'總重 {self.mass:.2f}kg, 推力範圍 [{self.min_thrust:.1f}, {self.max_thrust:.1f}]N, '
            f'安全空間 [±{self.bound_x[1]}m, ±{self.bound_y[1]}m, {self.bound_z[1]}m])'
        )

    def _on_parameter_change(self, params):
        for param in params:
            if param.name == 'takeoff_altitude':
                self.default_takeoff_z = float(param.value)
            elif param.name == 'takeoff_climb_rate':
                self.takeoff_climb_rate = float(param.value)
            elif param.name == 'landing_descend_rate':
                self.landing_descend_rate = float(param.value)
            elif param.name == 'odom_timeout_sec':
                self.odom_timeout_sec = float(param.value)
            elif param.name == 'emergency_max_descent_sec':
                self.emergency_max_descent_sec = float(param.value)
            elif param.name == 'auto_yaw_lookahead':
                self.auto_yaw_lookahead = bool(param.value)
            elif param.name == 'l1_lookahead_dist':
                self.l1_lookahead_dist = max(0.2, float(param.value))
            elif param.name == 'wind_integral_retention':
                self.wind_integral_retention = max(0.0, min(1.0, float(param.value)))
            elif param.name == 'mass':
                self.mass = max(0.10, float(param.value))
                self.nominal_hover_thrust = self.mass * self.gravity
                self.hover_thrust = self.nominal_hover_thrust
                if self.min_thrust >= self.nominal_hover_thrust:
                    self.min_thrust = round(0.30 * self.nominal_hover_thrust, 2)
                if self.max_thrust < 1.35 * self.nominal_hover_thrust:
                    self.max_thrust = round(1.60 * self.nominal_hover_thrust, 2)
            elif param.name == 'min_thrust':
                self.min_thrust = max(0.0, float(param.value))
                if self.min_thrust >= self.nominal_hover_thrust:
                    self.min_thrust = round(0.30 * self.nominal_hover_thrust, 2)
            elif param.name == 'max_thrust':
                self.max_thrust = max(self.min_thrust + 1.0, float(param.value))
            elif param.name == 'require_ekf_healthy':
                self.require_ekf_healthy = bool(param.value)
            elif param.name == 'fence_radius':
                r = max(1.0, float(param.value))
                self.bound_x = [-r, r]
                self.bound_y = [-r, r]
            elif param.name == 'fence_alt_max':
                z_max = max(1.5, float(param.value))
                self.bound_z = [self.bound_z[0], z_max]
            elif param.name == 'control_mode':
                mode_val = str(param.value).strip().lower()
                if mode_val not in ('dual', 'auto', 'attitude', 'velocity'):
                    return SetParametersResult(
                        successful=False,
                        reason="control_mode must be 'dual', 'auto', 'attitude', or 'velocity'"
                    )
                self.control_mode = mode_val
        return SetParametersResult(successful=True, reason='MissionPlanner parameters updated')

    def compute_l1_carrot_velocity(
        self,
        start_x: float,
        start_y: float,
        end_x: float,
        end_y: float,
        curr_x: float,
        curr_y: float
    ):
        """
        實作 L1 / Carrot-Chasing 航段直線軌跡追蹤演算法.

        給定航段起點 A=(start_x, start_y) 與終點 B=(end_x, end_y)，以及機體當前位置 P=(curr_x, curr_y)：
        1. 計算 P 在航段 AB 上的正交投影比例 s_proj 與投影點 P_proj。
        2. 計算橫向偏航距誤差 (Cross-Track Error, XTE = ||P - P_proj||)。
        3. 沿航段方向推進前瞻距離 L_lookahead 取得虛擬胡蘿蔔目標點 P_carrot，
           產生同時收斂橫向偏航誤差與沿航段前進的平滑目標世界速度 (vx_des, vy_des)。
        """
        ab_x = end_x - start_x
        ab_y = end_y - start_y
        seg_len = math.hypot(ab_x, ab_y)
        dist_to_end = math.hypot(end_x - curr_x, end_y - curr_y)

        if seg_len < 0.05:
            err_x = end_x - curr_x
            err_y = end_y - curr_y
            vx = max(-self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_x))
            vy = max(-self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_y))
            return vx, vy, 0.0, dist_to_end

        ux = ab_x / seg_len
        uy = ab_y / seg_len
        ap_x = curr_x - start_x
        ap_y = curr_y - start_y

        # 投影長度並夾限於航段區間 [0, seg_len]
        proj_len = max(0.0, min(seg_len, ap_x * ux + ap_y * uy))

        # 帶符號橫向偏航誤差 (Signed Cross-Track Error)
        xte = abs(ap_x * (-uy) + ap_y * ux)

        # 動態前瞻距離：當橫向偏航較大時縮短前瞻距離以優先拉回航線
        lookahead = max(0.30, self.l1_lookahead_dist - 0.5 * min(xte, self.l1_lookahead_dist))
        carrot_len = min(seg_len, proj_len + lookahead)
        carrot_x = start_x + carrot_len * ux
        carrot_y = start_y + carrot_len * uy

        err_carrot_x = carrot_x - curr_x
        err_carrot_y = carrot_y - curr_y
        err_norm = math.hypot(err_carrot_x, err_carrot_y)

        # 接近終點時平滑減速，航段中維持巡航速度
        desired_speed = min(self.max_velocity, self.kp_pos_xy * dist_to_end)
        if err_norm > 1e-4:
            vx = desired_speed * (err_carrot_x / err_norm)
            vy = desired_speed * (err_carrot_y / err_norm)
        else:
            vx = 0.0
            vy = 0.0

        return vx, vy, xte, dist_to_end

    def publish_control_commands(self, cmd_msg: Twist, vel_msg: Twist):
        """
        依據 `control_mode` 發布姿態推力指令 (`/cmd_attitude`) 與/或 世界系速度指令 (`/cmd_vel`).

        注意：即使在 `velocity` 模式下仍同步發布 `/cmd_attitude` 供 HUD 儀表板即時顯示目標姿態與估算推力，
        下位機 MAVLink 通道仲裁由 `ardupilot_mavlink_bridge` 之 `control_mode` 嚴格把關。
        """
        if self.control_mode in ('dual', 'auto', 'attitude', 'velocity'):
            self.cmd_pub.publish(cmd_msg)
        if self.control_mode in ('dual', 'auto', 'velocity'):
            self.cmd_vel_pub.publish(vel_msg)

        # 發布高層導航與風場干擾估測遙測指標 (/drone/nav_metrics)
        nav_msg = Float64MultiArray()
        wind_acc_x = self.ki_vel_xy * self.integral_vx
        wind_acc_y = self.ki_vel_xy * self.integral_vy
        nav_msg.data = [
            float(self.current_wp_idx),
            float(self.dist_to_target),
            float(self.cross_track_error),
            float(wind_acc_x),
            float(wind_acc_y),
            float(self.z_ref)
        ]
        self.nav_metrics_pub.publish(nav_msg)

    def learned_hover_callback(self, msg: Float64):
        """接收底層 HoverThrustLearner 發布之線上自適應學習懸停推力並夾限保護."""
        val = float(msg.data)
        if math.isfinite(val) and val > 1.0:
            min_h = 0.75 * self.nominal_hover_thrust
            max_h = 1.35 * self.nominal_hover_thrust
            self.hover_thrust = max(min_h, min(max_h, val))

    def ekf_health_callback(self, msg: Bool):
        """
        接收飛控 EKF3 健康度狀態 (`/ardupilot/ekf_healthy`).

        - 若在地面 STANDBY 且已收到 /odom，待 EKF3 收斂健康後自動解鎖進入 TAKEOFF；
        - 若在空中飛行時 EKF3 失去健康度 (例如進入 ConstPosMode 或感測器發散)，立即觸發 EMERGENCY 水平緩降保護！
        """
        self.ekf_healthy = bool(msg.data)
        if not self.ekf_healthy:
            if self.state not in (
                FlightState.STANDBY, FlightState.LANDING, FlightState.EMERGENCY
            ):
                self.get_logger().error(
                    '🚨 [EKF3 Failsafe] 飛控 EKF3 狀態不健康 '
                    '(/ardupilot/ekf_healthy=False)！強制切換至 EMERGENCY 水平緩降保護！'
                )
                self.transition_to(FlightState.EMERGENCY)
        else:
            if self.state == FlightState.STANDBY and self.has_odom and self.is_armed:
                self.z_ref = max(self.current_z + 0.35, 0.50)
                self.target_yaw = self.current_yaw
                self.transition_to(FlightState.TAKEOFF)

    def armed_state_callback(self, msg: Bool):
        """同步底層飛控解鎖/上鎖狀態，防止 GCS 緊急上鎖後重解鎖直接暴衝起飛."""
        armed = bool(msg.data)
        now = time.monotonic()
        if not armed:
            if now < self._arm_cmd_grace_until:
                return
            was_armed = (self._prev_armed_msg is True) or self.is_armed
            self.is_armed = False
            self._prev_armed_msg = False
            if was_armed:
                self.integral_z = 0.0
                self.integral_vx = 0.0
                self.integral_vy = 0.0
                self.cmd_pitch_smoothed = 0.0
                self.cmd_roll_smoothed = 0.0
                if self.state not in (
                    FlightState.STANDBY, FlightState.LANDING, FlightState.EMERGENCY
                ):
                    self.transition_to(FlightState.STANDBY)
        else:
            self.is_armed = True
            self._prev_armed_msg = True

    def transition_to(self, new_state: FlightState):
        """執行標準 FSM 狀態切換、L1 航段錨定與邊界感知無擾動風場積分轉移."""
        if self.state == new_state:
            return

        old_state = self.state
        self.state = new_state

        if new_state == FlightState.EMERGENCY:
            self.integral_vx = 0.0
            self.integral_vy = 0.0
        elif new_state in (
            FlightState.HOVER,
            FlightState.RTH,
            FlightState.PATROL,
            FlightState.LANDING,
        ):
            # 保留定常風場補償積分項 (預設保留 85%)；若位於邊界排斥緩衝區內則依距離比例衰減暫態排斥積分
            min_horiz_dist = min(
                max(0.0, self.bound_x[1] - self.current_x),
                max(0.0, self.current_x - self.bound_x[0]),
                max(0.0, self.bound_y[1] - self.current_y),
                max(0.0, self.current_y - self.bound_y[0]),
            )
            boundary_scale = max(0.0, min(1.0, min_horiz_dist / max(0.1, self.safety_margin)))
            eff_retention = self.wind_integral_retention * boundary_scale
            self.integral_vx *= eff_retention
            self.integral_vy *= eff_retention

        if new_state in (
            FlightState.STANDBY, FlightState.MANUAL, FlightState.PATROL,
            FlightState.RTH, FlightState.LANDING, FlightState.EMERGENCY
        ):
            self._pending_goto_after_takeoff = None

        if new_state in (FlightState.PATROL, FlightState.RTH):
            self.seg_start_x = self.current_x
            self.seg_start_y = self.current_y

        if new_state in (FlightState.HOVER, FlightState.LANDING):
            # 鎖定當前水平位置 (無論從 MANUAL、PATROL 或 RTH 切入 LANDING 皆原地垂直降落，不飛向舊航點)
            self.target_x = max(
                self.bound_x[0] + 0.3, min(self.bound_x[1] - 0.3, self.current_x)
            )
            self.target_y = max(
                self.bound_y[0] + 0.3, min(self.bound_y[1] - 0.3, self.current_y)
            )
            self.seg_start_x = self.target_x
            self.seg_start_y = self.target_y
            self.cross_track_error = 0.0
            self.target_vx_body = 0.0
            self.target_vy_body = 0.0
            self.target_yaw_rate_input = 0.0
            self.position_locked = True
            self.was_moving = False

        if new_state == FlightState.LANDING:
            self.z_ref = max(0.0, self.current_z)
        elif new_state == FlightState.EMERGENCY:
            self.emergency_start_time = time.monotonic()
            self.emergency_disarmed = False
            self.cmd_pitch_smoothed = 0.0
            self.cmd_roll_smoothed = 0.0
            self.integral_z = 0.0
            self.target_vx_body = 0.0
            self.target_vy_body = 0.0
            self.target_yaw_rate_input = 0.0

        # 同步布林相容旗標
        self.rth_mode = (new_state == FlightState.RTH)
        self.patrol_mode = (new_state == FlightState.PATROL)

        self.get_logger().info(f'🔄 [FSM 狀態轉換] {old_state.value} -> {new_state.value}')

    def teleop_callback(self, msg: Twist):
        """
        接收上層鍵盤遙控指令.

        - msg.linear.x : 機體前方目標速度 (m/s)
        - msg.linear.y : 機體左方目標速度 (m/s)
        - msg.linear.z : 目標絕對高度 (m)
        - msg.angular.z: 目標偏航角速度 (rad/s)
        - msg.angular.y: 導航模式信標 (2.0 = RTH, 1.0 = PATROL, -2.0 = LANDING, <=0.0 = 手動/懸停)
        """
        speed_cmd = math.hypot(msg.linear.x, msg.linear.y)
        self.target_vx_body = float(msg.linear.x)
        self.target_vy_body = float(msg.linear.y)

        if msg.linear.z > 0.1:
            self.target_z = float(max(self.bound_z[0], min(self.bound_z[1], msg.linear.z)))

        self.target_yaw_rate_input = float(msg.angular.z)

        # 依據模式信標與速度指令驅動 FSM 狀態轉換
        if msg.angular.y > 1.5:
            self.target_vx_body = 0.0
            self.target_vy_body = 0.0
            if self.state != FlightState.RTH:
                self.get_logger().info(
                    f'🏠 一鍵返航啟動！目標坐標: '
                    f'({self.home_x:.2f}, {self.home_y:.2f}, {self.home_z:.2f})'
                )
            self.transition_to(FlightState.RTH)
        elif msg.angular.y < -1.5:
            self.target_vx_body = 0.0
            self.target_vy_body = 0.0
            self.transition_to(FlightState.LANDING)
        elif msg.angular.y > 0.5:
            self.target_vx_body = 0.0
            self.target_vy_body = 0.0
            self.transition_to(FlightState.PATROL)
        elif speed_cmd > 0.05:
            if self.state == FlightState.LANDING and self.current_z < 0.20:
                # 若已在地面降落待命，重新打舵則先重置水平速度並觸發安全平滑起飛
                self.target_vx_body = 0.0
                self.target_vy_body = 0.0
                self.z_ref = max(self.current_z + 0.35, 0.50)
                self.is_armed = True
                self._arm_cmd_grace_until = time.monotonic() + 0.5
                arm_msg = Bool()
                arm_msg.data = True
                self.arm_pub.publish(arm_msg)
                self.transition_to(FlightState.TAKEOFF)
            elif self.state not in (
                FlightState.STANDBY, FlightState.TAKEOFF, FlightState.LANDING
            ):
                self.transition_to(FlightState.MANUAL)
        else:
            # 停止打舵或收到急停信標 (angular.y <= 0.0)
            if self.state in (FlightState.MANUAL, FlightState.PATROL, FlightState.RTH):
                self.transition_to(FlightState.HOVER)
            elif (
                self.state == FlightState.LANDING
                and self.current_z >= 0.20
                and abs(msg.angular.y) < 0.1
            ):
                self.target_z = max(
                    self.bound_z[0] + 0.1, min(self.bound_z[1] - 0.1, self.current_z)
                )
                self.z_ref = self.target_z
                self.transition_to(FlightState.HOVER)

    def goto_pose_callback(self, msg: PoseStamped):
        """接收來自 Mission Planner / 外部 GCS 之導引目標點 (GUIDED Fly-To-Here / Takeoff)."""
        if self.state == FlightState.EMERGENCY:
            self.get_logger().warn('⚠️ 處於 EMERGENCY 保護狀態，忽略 /drone/goto_pose 指令')
            return

        gx = max(self.bound_x[0] + 0.3, min(self.bound_x[1] - 0.3, float(msg.pose.position.x)))
        gy = max(self.bound_y[0] + 0.3, min(self.bound_y[1] - 0.3, float(msg.pose.position.y)))
        gz = max(self.bound_z[0] + 0.1, min(self.bound_z[1] - 0.1, float(msg.pose.position.z)))

        if (self.state == FlightState.LANDING and self.current_z < 0.20) or (
            self.state == FlightState.STANDBY and self.has_odom and self.ekf_healthy
        ):
            self.target_vx_body = 0.0
            self.target_vy_body = 0.0
            self.target_z = gz
            self.z_ref = max(self.current_z + 0.35, 0.50)
            self.is_armed = True
            self._arm_cmd_grace_until = time.monotonic() + 0.5
            arm_msg = Bool()
            arm_msg.data = True
            self.arm_pub.publish(arm_msg)
            self.transition_to(FlightState.TAKEOFF)
            self._pending_goto_after_takeoff = (gx, gy, gz)
            self.get_logger().info(f'🚀 [GCS Takeoff] 觸發安全平滑起飛至目標高度 {gz:.2f}m')
            return

        if self.state != FlightState.STANDBY:
            self.transition_to(FlightState.HOVER)
            self.target_x = gx
            self.target_y = gy
            self.target_z = gz
            self.seg_start_x = self.current_x
            self.seg_start_y = self.current_y
            self.was_moving = False
            self.position_locked = True
            dist_xy = math.hypot(gx - self.current_x, gy - self.current_y)
            if self.auto_yaw_lookahead and dist_xy > 0.25:
                self.target_yaw = math.atan2(gy - self.current_y, gx - self.current_x)
            self.get_logger().info(
                f'🎯 [GCS Fly-To] 目標定點切換為 ENU=({gx:.2f}, {gy:.2f}, {gz:.2f})'
            )

    def patrol_waypoints_callback(self, msg: Float64MultiArray):
        """接收來自 Mission Planner PLAN 頁籤上傳之 3D 巡航航點清單."""
        data = list(msg.data)
        if len(data) < 3:
            return
        new_wps = []
        for i in range(0, len(data) - 2, 3):
            wx = max(self.bound_x[0] + 0.3, min(self.bound_x[1] - 0.3, float(data[i])))
            wy = max(self.bound_y[0] + 0.3, min(self.bound_y[1] - 0.3, float(data[i + 1])))
            wz = max(self.bound_z[0] + 0.1, min(self.bound_z[1] - 0.1, float(data[i + 2])))
            new_wps.append((wx, wy, wz))
        if new_wps:
            self.patrol_waypoints = new_wps
            self.current_wp_idx = 0
            self.seg_start_x = self.current_x
            self.seg_start_y = self.current_y
            self.get_logger().info(
                f'🗺️ [GCS Mission] 已更新 {len(new_wps)} 個巡航航點 (安全圍欄夾限完成)'
            )

    def odom_callback(self, msg: Odometry):
        """
        解析 Gazebo / 實機 /odom 里程計資訊.

        將機體座標系 (child_frame_id = base_link) 的線速度精準轉換至世界 ENU 坐標系！
        徹底消解因偏航旋轉引起的橢圓交叉耦合與週期性晃動。
        """
        self.last_odom_time = time.monotonic()

        pos = msg.pose.pose.position
        self.current_x = pos.x
        self.current_y = pos.y
        self.current_z = pos.z

        # 從四元數萃取機頭航向角 Yaw (ψ)
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

        # 座標旋轉變換：R_z(ψ) 將機體 base_link 速度轉為世界 ENU 速度
        cos_y = math.cos(self.current_yaw)
        sin_y = math.sin(self.current_yaw)
        raw_vx_body = msg.twist.twist.linear.x
        raw_vy_body = msg.twist.twist.linear.y

        raw_world_vx = raw_vx_body * cos_y - raw_vy_body * sin_y
        raw_world_vy = raw_vx_body * sin_y + raw_vy_body * cos_y
        raw_world_vz = msg.twist.twist.linear.z

        # 線速度一階低通濾波 (Low-Pass Filter) 抑制數值噪聲
        alpha = 0.6
        if not self.has_odom:
            self.current_vx = raw_world_vx
            self.current_vy = raw_world_vy
            self.current_vz = raw_world_vz
            self.prev_vx = raw_world_vx
            self.prev_vy = raw_world_vy
            self.target_x = self.current_x
            self.target_y = self.current_y
            self.seg_start_x = self.current_x
            self.seg_start_y = self.current_y
            self.home_x = self.current_x
            self.home_y = self.current_y
            self.home_z = self.default_takeoff_z
            self.z_ref = max(self.current_z + 0.35, 0.50)
            self.target_yaw = self.current_yaw
            self.position_locked = True
            self.has_odom = True
            if self.ekf_healthy and self.is_armed:
                self.transition_to(FlightState.TAKEOFF)
        else:
            self.current_vx = alpha * raw_world_vx + (1.0 - alpha) * self.current_vx
            self.current_vy = alpha * raw_world_vy + (1.0 - alpha) * self.current_vy
            self.current_vz = alpha * raw_world_vz + (1.0 - alpha) * self.current_vz
            if self.state == FlightState.STANDBY and self.ekf_healthy and self.is_armed:
                self.z_ref = max(self.current_z + 0.35, 0.50)
                self.target_yaw = self.current_yaw
                self.transition_to(FlightState.TAKEOFF)
            elif self.state == FlightState.EMERGENCY and self.ekf_healthy:
                # 里程計與 EKF3 恢復連線：同步當前高度與航向，避免高度/姿態階躍跳變
                self.prev_vx = self.current_vx
                self.prev_vy = self.current_vy
                self.deriv_vx_filt = 0.0
                self.deriv_vy_filt = 0.0
                self.target_yaw = self.current_yaw
                if self.emergency_disarmed:
                    arm_msg = Bool()
                    arm_msg.data = True
                    self.arm_pub.publish(arm_msg)
                    self.emergency_disarmed = False
                if self.current_z < 0.20:
                    self.z_ref = max(self.current_z + 0.35, 0.50)
                    self.transition_to(FlightState.TAKEOFF)
                else:
                    self.z_ref = max(self.bound_z[0], min(self.bound_z[1], self.current_z))
                    self.target_z = max(
                        self.bound_z[0] + 0.1, min(self.bound_z[1] - 0.1, self.current_z)
                    )
                    self.transition_to(FlightState.HOVER)

    def update_spatial_perception(self):
        """軟體空間感知系統：計算機體與 6 方位虛擬環境邊界的即時距離."""
        d_front = max(0.0, self.bound_x[1] - self.current_x)
        d_back = max(0.0, self.current_x - self.bound_x[0])
        d_left = max(0.0, self.bound_y[1] - self.current_y)
        d_right = max(0.0, self.current_y - self.bound_y[0])
        d_top = max(0.0, self.bound_z[1] - self.current_z)
        d_bottom = max(0.0, self.current_z - self.bound_z[0])

        self.spatial_distances = [d_front, d_back, d_left, d_right, d_top, d_bottom]

        sensor_msg = Float64MultiArray()
        sensor_msg.data = [float(d) for d in self.spatial_distances]
        self.sensor_pub.publish(sensor_msg)

    def publish_state(self):
        """發布當前 FSM 狀態字串至 `/drone/flight_state`."""
        state_msg = String()
        state_msg.data = self.state.value
        self.state_pub.publish(state_msg)

    def control_loop(self):
        """
        50Hz 核心控制迴圈.

        看門狗檢查 -> 空間感測 -> 8 態 FSM + L1 航段導引決策 -> 中環速度 PID (D-on-M) -> 姿態反解 -> 雙軌輸出
        """
        cmd_msg = Twist()
        vel_msg = Twist()

        if (
            not self.has_odom
            or not self.is_armed
            or (self.state == FlightState.STANDBY and not self.ekf_healthy)
        ):
            self.publish_state()
            cmd_msg.linear.z = 0.0
            self.publish_control_commands(cmd_msg, vel_msg)
            return

        # -------------------------------------------------------------
        # 步驟 0：里程計看門狗逾時與 EKF3 健康度檢查 (Odom & EKF Watchdog Failsafe)
        # -------------------------------------------------------------
        elapsed_since_odom = time.monotonic() - self.last_odom_time
        if elapsed_since_odom > self.odom_timeout_sec or not self.ekf_healthy:
            if self.state != FlightState.EMERGENCY:
                self.get_logger().error(
                    f'🚨 [Watchdog Failsafe] 里程計逾時或 EKF3 異常 '
                    f'(odom_dt={elapsed_since_odom:.2f}s, ekf_ok={self.ekf_healthy})！'
                    '強制切換至 EMERGENCY 水平緩降保護！'
                )
                self.transition_to(FlightState.EMERGENCY)

            self.publish_state()
            emergency_elapsed = max(0.0, time.monotonic() - self.emergency_start_time)
            # 根據斷線前最後高度與緩降速率估算剩餘高度，避免因斷線後 current_z 凍結而永遠維持推力
            est_remaining_z = max(
                0.0, self.current_z - self.landing_descend_rate * emergency_elapsed
            )

            if est_remaining_z > 0.15 and emergency_elapsed < self.emergency_max_descent_sec:
                cmd_msg.linear.z = float(0.90 * self.hover_thrust)
                vel_msg.linear.z = float(-self.landing_descend_rate)
            else:
                cmd_msg.linear.z = 0.0
                vel_msg.linear.z = 0.0
                if not self.emergency_disarmed:
                    arm_msg = Bool()
                    arm_msg.data = False
                    self.arm_pub.publish(arm_msg)
                    self.emergency_disarmed = True

            cmd_msg.angular.x = 0.0
            cmd_msg.angular.y = 0.0
            cmd_msg.angular.z = 0.0
            self.publish_control_commands(cmd_msg, vel_msg)
            return

        # 更新空間感知感測器與邊界限制
        self.update_spatial_perception()
        d_front, d_back, d_left, d_right, d_top, d_bottom = self.spatial_distances

        # -------------------------------------------------------------
        # 步驟 1：地面離地保護與平滑起飛軌跡生成 (Smooth Takeoff Trajectory)
        # -------------------------------------------------------------
        if self.state == FlightState.TAKEOFF:
            # 平滑推進目標參考高度 z_ref(t) = min(target_z, z_ref + v_climb * dt)
            self.z_ref = min(self.target_z, self.z_ref + self.takeoff_climb_rate * self.dt)
            if abs(self.current_z - self.target_z) < 0.15 and abs(self.current_vz) < 0.25:
                self.z_ref = self.target_z
                self.transition_to(FlightState.HOVER)
                if self._pending_goto_after_takeoff is not None:
                    pgx, pgy, pgz = self._pending_goto_after_takeoff
                    self._pending_goto_after_takeoff = None
                    self.target_x = pgx
                    self.target_y = pgy
                    self.target_z = pgz
                    dist_pg = math.hypot(pgx - self.current_x, pgy - self.current_y)
                    if self.auto_yaw_lookahead and dist_pg > 0.25:
                        self.target_yaw = math.atan2(pgy - self.current_y, pgx - self.current_x)
        elif self.state == FlightState.LANDING:
            # 平滑垂直下降軌跡
            self.z_ref = max(0.0, self.z_ref - self.landing_descend_rate * self.dt)
            if self.current_z < 0.14:
                # 已觸地：切斷推力、歸零平滑傾角並重置積分器
                self.integral_z = 0.0
                self.integral_vx = 0.0
                self.integral_vy = 0.0
                self.cmd_pitch_smoothed = 0.0
                self.cmd_roll_smoothed = 0.0
                self.publish_state()
                cmd_msg.linear.z = 0.0
                self.publish_control_commands(cmd_msg, vel_msg)
                return
        else:
            # 在空中正常飛行時，平滑跟隨 target_z
            max_z_step = self.takeoff_climb_rate * self.dt
            dz_target = max(-max_z_step, min(max_z_step, self.target_z - self.z_ref))
            self.z_ref += dz_target

        # 地面防翻車保護：當高度低於 0.15m 時，鎖定水平位置原點並禁止任何 Roll/Pitch 傾角
        if self.current_z < 0.15 and self.state != FlightState.LANDING:
            self.target_x = self.current_x
            self.target_y = self.current_y
            self.seg_start_x = self.current_x
            self.seg_start_y = self.current_y
            self.home_x = self.current_x
            self.home_y = self.current_y
            self.integral_vx = 0.0
            self.integral_vy = 0.0
            self.cmd_pitch_smoothed = 0.0
            self.cmd_roll_smoothed = 0.0
            self.target_yaw = self.current_yaw

            # 使用連續平滑的 z_ref 計算起飛推力，避免硬編碼階躍突變
            err_z_ground = max(0.25, self.z_ref - self.current_z)
            takeoff_thrust = (
                self.hover_thrust + (self.kp_z * err_z_ground) - (self.kd_z * self.current_vz)
            )
            takeoff_cap = max(self.hover_thrust + 3.14, self.max_thrust * 0.90)
            cmd_msg.linear.z = float(
                max(self.hover_thrust + 1.2, min(takeoff_cap, takeoff_thrust))
            )
            cmd_msg.angular.x = 0.0
            cmd_msg.angular.y = 0.0
            cmd_msg.angular.z = 0.0

            vel_msg.linear.z = float(min(self.takeoff_climb_rate, err_z_ground))
            self.publish_state()
            self.publish_control_commands(cmd_msg, vel_msg)
            return

        # -------------------------------------------------------------
        # 步驟 2：8 態 FSM 與 L1 航段導引決策 (RTH / PATROL / LANDING / MANUAL / HOVER)
        # -------------------------------------------------------------
        cos_yaw = math.cos(self.current_yaw)
        sin_yaw = math.sin(self.current_yaw)
        speed_cmd = math.hypot(self.target_vx_body, self.target_vy_body)

        if self.state == FlightState.RTH or self.rth_mode:
            # === 一鍵返航模式 (RETURN-TO-HOME, RTH + L1 航跡導引) ===
            self.target_x = self.home_x
            self.target_y = self.home_y
            self.target_z = max(self.home_z, 2.0)  # 返航巡航安全高度

            vx_desired_world, vy_desired_world, self.cross_track_error, dist_to_home = (
                self.compute_l1_carrot_velocity(
                    self.seg_start_x, self.seg_start_y,
                    self.target_x, self.target_y,
                    self.current_x, self.current_y
                )
            )
            self.dist_to_target = dist_to_home
            horiz_speed = math.hypot(self.current_vx, self.current_vy)

            if self.auto_yaw_lookahead and dist_to_home > 0.45:
                if math.hypot(vx_desired_world, vy_desired_world) > 0.05:
                    self.target_yaw = math.atan2(vy_desired_world, vx_desired_world)
                else:
                    self.target_yaw = math.atan2(
                        self.target_y - self.current_y, self.target_x - self.current_x
                    )
            else:
                self.target_yaw = 0.0  # 抵達起飛點上方後機頭回正朝向東/基準方向

            # 若已精準收斂回到起飛點上方 (< 0.15m 且地速 < 0.10m/s)，保持鎖定
            if dist_to_home < 0.15 and horiz_speed < 0.10:
                self.position_locked = True

        elif self.state == FlightState.PATROL or self.patrol_mode:
            # === 自主空間巡航模式 (Autonomous Bounded Patrol + L1 航段追蹤) ===
            wp = self.patrol_waypoints[self.current_wp_idx]
            self.target_x, self.target_y, self.target_z = wp

            # 到達當前航點 (距離 < 0.4m) 則切換至下一個航點，並以舊航點作為新 L1 航段起點
            dist_to_wp = math.hypot(self.target_x - self.current_x, self.target_y - self.current_y)
            if dist_to_wp < 0.4:
                self.seg_start_x = self.target_x
                self.seg_start_y = self.target_y
                self.current_wp_idx = (self.current_wp_idx + 1) % len(self.patrol_waypoints)
                wp = self.patrol_waypoints[self.current_wp_idx]
                self.target_x, self.target_y, self.target_z = wp
                self.integral_vx *= self.wind_integral_retention
                self.integral_vy *= self.wind_integral_retention

            vx_desired_world, vy_desired_world, self.cross_track_error, self.dist_to_target = (
                self.compute_l1_carrot_velocity(
                    self.seg_start_x, self.seg_start_y,
                    self.target_x, self.target_y,
                    self.current_x, self.current_y
                )
            )
            if self.auto_yaw_lookahead and self.dist_to_target > 0.45:
                if math.hypot(vx_desired_world, vy_desired_world) > 0.05:
                    self.target_yaw = math.atan2(vy_desired_world, vx_desired_world)
                else:
                    self.target_yaw = math.atan2(
                        self.target_y - self.current_y, self.target_x - self.current_x
                    )

        elif self.state == FlightState.LANDING:
            # === 平滑垂直降落模式 (SMOOTH VERTICAL LANDING) ===
            # 嚴格鎖定進入降落時的水平位置，並透過中環速度 PID 對水平初速進行主動煞車阻尼
            err_pos_x = self.target_x - self.current_x
            err_pos_y = self.target_y - self.current_y
            self.dist_to_target = math.hypot(err_pos_x, err_pos_y)
            self.cross_track_error = 0.0
            vx_desired_world = max(
                -self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_x)
            )
            vy_desired_world = max(
                -self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_y)
            )

        elif (
            self.state == FlightState.MANUAL
            or (self.state != FlightState.TAKEOFF and speed_cmd > 0.05)
        ):
            # === 鍵盤打舵機動飛行 (MANEUVERING) ===
            v_cmd_world_x = self.target_vx_body * cos_yaw - self.target_vy_body * sin_yaw
            v_cmd_world_y = self.target_vx_body * sin_yaw + self.target_vy_body * cos_yaw

            # 邊界軟體防撞排斥場 (Software Boundary Repulsion & Soft Braking)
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
            self.seg_start_x = self.current_x
            self.seg_start_y = self.current_y
            self.dist_to_target = 0.0
            self.cross_track_error = 0.0
            self.was_moving = True
            self.position_locked = False
        else:
            # === 鬆手自動煞車與定點懸停 (HOVER / AUTO-BRAKE & POSITION HOLD) ===
            if self.was_moving:
                self.target_x = max(
                    self.bound_x[0] + 0.3, min(self.bound_x[1] - 0.3, self.current_x)
                )
                self.target_y = max(
                    self.bound_y[0] + 0.3, min(self.bound_y[1] - 0.3, self.current_y)
                )
                self.was_moving = False
                self.position_locked = True
                self.integral_vx *= self.wind_integral_retention
                self.integral_vy *= self.wind_integral_retention

            err_pos_x = self.target_x - self.current_x
            err_pos_y = self.target_y - self.current_y
            self.dist_to_target = math.hypot(err_pos_x, err_pos_y)
            self.cross_track_error = 0.0
            vx_desired_world = max(
                -self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_x)
            )
            vy_desired_world = max(
                -self.max_velocity, min(self.max_velocity, self.kp_pos_xy * err_pos_y)
            )

        # -------------------------------------------------------------
        # 步驟 3：中環速度 PID 控制器 (World Frame, D-on-M + PT1 + 條件抗飽和)
        # -------------------------------------------------------------
        err_vel_x = vx_desired_world - self.current_vx
        err_vel_y = vy_desired_world - self.current_vy

        # 對實際世界速度取負微分 (Derivative on Measurement)，徹底消除目標階躍之微分衝擊！
        raw_d_vx = -(self.current_vx - self.prev_vx) / self.dt
        raw_d_vy = -(self.current_vy - self.prev_vy) / self.dt
        self.prev_vx = self.current_vx
        self.prev_vy = self.current_vy
        self.prev_err_vx = err_vel_x
        self.prev_err_vy = err_vel_y

        # PT1 一階低通濾波器 (截止頻率 vel_fltd_hz = 10Hz)
        rc_v = 1.0 / (2.0 * math.pi * max(1.0, self.vel_fltd_hz))
        alpha_v = self.dt / (rc_v + self.dt)
        self.deriv_vx_filt += alpha_v * (raw_d_vx - self.deriv_vx_filt)
        self.deriv_vy_filt += alpha_v * (raw_d_vy - self.deriv_vy_filt)

        a_max = 2.0

        # 雙向條件抗積分飽和 (當總加速度飽和且誤差同向時立即鎖定積分，含 integral=0 初態)
        a_pre_x = (
            (self.kp_vel_xy * err_vel_x)
            + (self.ki_vel_xy * self.integral_vx)
            + (self.kd_vel_xy * self.deriv_vx_filt)
        )
        a_pre_y = (
            (self.kp_vel_xy * err_vel_y)
            + (self.ki_vel_xy * self.integral_vy)
            + (self.kd_vel_xy * self.deriv_vy_filt)
        )

        sat_x = abs(a_pre_x) >= a_max and (err_vel_x * a_pre_x > 0.0)
        sat_y = abs(a_pre_y) >= a_max and (err_vel_y * a_pre_y > 0.0)

        if not sat_x:
            new_ix = self.integral_vx + err_vel_x * self.dt
            self.integral_vx = max(-self.integral_limit, min(self.integral_limit, new_ix))
        if not sat_y:
            new_iy = self.integral_vy + err_vel_y * self.dt
            self.integral_vy = max(-self.integral_limit, min(self.integral_limit, new_iy))

        a_des_world_x = (
            (self.kp_vel_xy * err_vel_x)
            + (self.ki_vel_xy * self.integral_vx)
            + (self.kd_vel_xy * self.deriv_vx_filt)
        )
        a_des_world_y = (
            (self.kp_vel_xy * err_vel_y)
            + (self.ki_vel_xy * self.integral_vy)
            + (self.kd_vel_xy * self.deriv_vy_filt)
        )

        a_des_world_x = max(-a_max, min(a_max, a_des_world_x))
        a_des_world_y = max(-a_max, min(a_max, a_des_world_y))

        # -------------------------------------------------------------
        # 步驟 4：期望世界加速度投影至機體坐標系 (World Acc -> Body Acc)
        # -------------------------------------------------------------
        # R_z(-ψ): 順時針轉向機體系
        a_des_body_x = a_des_world_x * cos_yaw + a_des_world_y * sin_yaw
        a_des_body_y = -a_des_world_x * sin_yaw + a_des_world_y * cos_yaw

        # -------------------------------------------------------------
        # 步驟 5：反解目標姿態角 (Pitch & Roll) 與變化率平滑
        # -------------------------------------------------------------
        raw_pitch = math.atan2(a_des_body_x, self.gravity)
        raw_roll = math.atan2(-a_des_body_y, self.gravity)

        clamped_pitch = max(-self.max_tilt_angle, min(self.max_tilt_angle, raw_pitch))
        clamped_roll = max(-self.max_tilt_angle, min(self.max_tilt_angle, raw_roll))

        # 姿態角斜率限制 (每步 0.02s 最多改變 0.8度，消除階躍震盪)
        max_angle_step = math.radians(40.0) * self.dt
        delta_pitch = max(
            -max_angle_step, min(max_angle_step, clamped_pitch - self.cmd_pitch_smoothed)
        )
        delta_roll = max(
            -max_angle_step, min(max_angle_step, clamped_roll - self.cmd_roll_smoothed)
        )

        self.cmd_pitch_smoothed += delta_pitch
        self.cmd_roll_smoothed += delta_roll

        # -------------------------------------------------------------
        # 步驟 6：航向角 (Yaw) 閉環主動鎖定演算法 (消除慢性自轉偏航)
        # -------------------------------------------------------------
        if abs(self.target_yaw_rate_input) > 0.01:
            # 操作員正在打舵旋轉：平滑推進目標偏航角
            self.target_yaw += self.target_yaw_rate_input * self.dt
            self.target_yaw = math.atan2(math.sin(self.target_yaw), math.cos(self.target_yaw))
            cmd_yaw_rate = self.target_yaw_rate_input
        else:
            # 鬆開轉向鍵時：閉環維持鎖定當前目標航向角！
            yaw_err = math.atan2(
                math.sin(self.target_yaw - self.current_yaw),
                math.cos(self.target_yaw - self.current_yaw),
            )
            cmd_yaw_rate = max(-1.0, min(1.0, 1.8 * yaw_err))

        # -------------------------------------------------------------
        # 步驟 7：垂直高度 PID 控制器 (追蹤平滑軌跡 z_ref) 與傾角推力補償
        # -------------------------------------------------------------
        if self.state != FlightState.LANDING:
            self.target_z = max(
                self.bound_z[0] + 0.1, min(self.bound_z[1] - 0.1, self.target_z)
            )
            z_setpoint = max(self.bound_z[0], min(self.bound_z[1], self.z_ref))
        else:
            z_setpoint = self.z_ref

        err_z = z_setpoint - self.current_z
        vz_desired_world = max(-1.0, min(self.takeoff_climb_rate, 1.5 * err_z))

        self.integral_z += err_z * self.dt
        self.integral_z = max(-1.0, min(1.0, self.integral_z))

        base_thrust = (
            self.hover_thrust
            + (self.kp_z * err_z)
            + (self.ki_z * self.integral_z)
            - (self.kd_z * self.current_vz)
        )

        tilt_factor = math.cos(self.cmd_pitch_smoothed) * math.cos(self.cmd_roll_smoothed)
        tilt_factor = max(0.85, tilt_factor)
        compensated_thrust = base_thrust / tilt_factor

        final_thrust = max(self.min_thrust, min(self.max_thrust, compensated_thrust))

        # -------------------------------------------------------------
        # 步驟 8：雙軌發布導航指令 (/cmd_attitude 與 /cmd_vel 與 /drone/flight_state)
        # -------------------------------------------------------------
        self.publish_state()

        cmd_msg.linear.z = float(final_thrust)
        cmd_msg.angular.x = float(self.cmd_roll_smoothed)
        cmd_msg.angular.y = float(self.cmd_pitch_smoothed)
        cmd_msg.angular.z = float(cmd_yaw_rate)

        vel_msg.linear.x = float(vx_desired_world)
        vel_msg.linear.y = float(vy_desired_world)
        vel_msg.linear.z = float(vz_desired_world)
        vel_msg.angular.z = float(cmd_yaw_rate)

        self.publish_control_commands(cmd_msg, vel_msg)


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
