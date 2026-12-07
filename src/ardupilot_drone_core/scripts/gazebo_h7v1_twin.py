#!/usr/bin/env python3
"""
H7V1 實機 <-> Gazebo Harmonic 3D 數位孿生同步節點 (gazebo_h7v1_twin.py)

功能：
1. 訂閱實體翔大 H7V1 飛控發布的 `/ardupilot/pose` (或 `/odom` 備援)。
2. 透過 `ros_gz_bridge` 橋接的 `/world/<world_name>/set_pose` (`ros_gz_interfaces/srv/SetEntityPose`)
   以 30Hz 即時驅動 Gazebo 中的 1:1 ALAN X150 + H7V1 3D CAD 模型姿態與高度。
3. 自動基準高度偏移 (`base_altitude`, 預設 0.60 m) 與首幀氣壓高度歸零，確保裸板桌面測試傾斜機身時
   3D 模型懸浮於地面上方不穿模。
"""

import math
import subprocess
import threading
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float64, Float64MultiArray
from tf2_msgs.msg import TFMessage


class GazeboH7V1Twin(Node):
    def __init__(self):
        super().__init__('gazebo_h7v1_twin')

        self.declare_parameter('pose_topic', '/ardupilot/pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('world_name', 'empty')
        self.declare_parameter('model_name', 'quadrotor')
        self.declare_parameter('base_altitude', 0.60)
        self.declare_parameter('update_rate_hz', 30.0)
        self.declare_parameter('follow_position', True)
        self.declare_parameter('zero_alt_on_first_msg', True)
        self.declare_parameter('max_xy_m', 5.0)
        self.declare_parameter('tilt_translate', False)
        self.declare_parameter('tilt_deadzone_deg', 5.0)
        self.declare_parameter('tilt_speed_mps', 1.5)
        self.declare_parameter('auto_focus_camera', True)
        self.declare_parameter('headless', False)
        self.declare_parameter('pwm_lift_sim', False)
        self.declare_parameter('drone_mass_kg', 0.244)
        self.declare_parameter('max_motor_thrust_n', 4.2)
        self.declare_parameter('publish_synth_vio', False)
        self.declare_parameter('publish_synth_gps', False)
        self.declare_parameter('publish_synth_rangefinder', False)
        self.declare_parameter('home_lat', 24.9678)
        self.declare_parameter('home_lon', 121.1953)
        self.declare_parameter('home_alt_m', 140.0)

        self.pose_topic = str(self.get_parameter('pose_topic').value).strip()
        self.odom_topic = str(self.get_parameter('odom_topic').value).strip()
        self.world_name = str(self.get_parameter('world_name').value).strip()
        self.model_name = str(self.get_parameter('model_name').value).strip()
        self.base_altitude = float(self.get_parameter('base_altitude').value)
        self.update_rate_hz = max(1.0, min(60.0, float(self.get_parameter('update_rate_hz').value)))
        self.follow_position = bool(self.get_parameter('follow_position').value)
        self.zero_alt_on_first_msg = bool(self.get_parameter('zero_alt_on_first_msg').value)
        self.max_xy_m = max(0.5, float(self.get_parameter('max_xy_m').value))
        self.tilt_translate = bool(self.get_parameter('tilt_translate').value)
        self.tilt_deadzone_rad = math.radians(max(0.0, float(self.get_parameter('tilt_deadzone_deg').value)))
        self.tilt_speed_mps = max(0.1, float(self.get_parameter('tilt_speed_mps').value))
        self.auto_focus_camera = bool(self.get_parameter('auto_focus_camera').value)
        self.headless = bool(self.get_parameter('headless').value)
        self.pwm_lift_sim = bool(self.get_parameter('pwm_lift_sim').value)
        self.drone_mass_kg = max(0.05, float(self.get_parameter('drone_mass_kg').value))
        self.max_motor_thrust_n = max(0.5, float(self.get_parameter('max_motor_thrust_n').value))
        self.publish_synth_vio = bool(self.get_parameter('publish_synth_vio').value)
        self.publish_synth_gps = bool(self.get_parameter('publish_synth_gps').value)
        self.publish_synth_rangefinder = bool(self.get_parameter('publish_synth_rangefinder').value)
        self.home_lat = float(self.get_parameter('home_lat').value)
        self.home_lon = float(self.get_parameter('home_lon').value)
        self.home_alt_m = float(self.get_parameter('home_alt_m').value)

        self.service_name = f'/world/{self.world_name}/set_pose'
        self.client = self.create_client(SetEntityPose, self.service_name)

        self.has_pose = False
        self.using_primary_pose = False
        self.initial_z = None
        self.px = 0.0
        self.py = 0.0
        self.pz = 0.0
        self.virt_x = 0.0
        self.virt_y = 0.0
        self.virt_z = self.base_altitude
        self.virt_vx = 0.0
        self.virt_vy = 0.0
        self.virt_vz = 0.0
        self.motor_pwms = [1000.0, 1000.0, 1000.0, 1000.0]
        self.is_armed = False
        self._synth_tick = 0
        self.last_step_time = None
        self.qx = 0.0
        self.qy = 0.0
        self.qz = 0.0
        self.qw = 1.0

        self.in_flight = False
        self.synced_once = False
        self._waiting_srv_logged = False

        self.pose_sub = self.create_subscription(
            PoseStamped, self.pose_topic, self.pose_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10
        )
        self.motor_sub = self.create_subscription(
            Float64MultiArray, '/ardupilot/motor_outputs', self.motor_callback, 10
        )
        self.armed_sub = self.create_subscription(
            Bool, '/ardupilot/armed_state', self.armed_callback, 10
        )

        self.vision_odom_pub = self.create_publisher(Odometry, '/vision_odom', 10)
        self.twin_odom_pub = self.create_publisher(Odometry, '/ardupilot/twin_odom', 10)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.synth_gps_pub = self.create_publisher(NavSatFix, '/sim_sensor/gps_fix', 10)
        self.synth_rng_pub = self.create_publisher(Float64, '/sim_sensor/rangefinder', 10)

        self.timer = self.create_timer(1.0 / self.update_rate_hz, self.sync_step)
        if self.pwm_lift_sim:
            mode_desc = '實機 PWM 驅動升力與空間飛移 (pwm_lift_sim=True)'
        elif self.tilt_translate:
            mode_desc = '體感傾斜平移 (tilt_translate=True)'
        else:
            mode_desc = '實機位置+姿態同步 (tilt_translate=False)'
        self.get_logger().info(
            f'🛸 [Gazebo Digital Twin] 已啟動：{self.pose_topic} -> {self.service_name} '
            f'(model={self.model_name}, base_z={self.base_altitude:.2f}m, {self.update_rate_hz:.0f}Hz, {mode_desc})'
        )

    @staticmethod
    def _normalize_quat(qx: float, qy: float, qz: float, qw: float):
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if not math.isfinite(norm) or norm < 1e-6:
            return 0.0, 0.0, 0.0, 1.0
        return qx / norm, qy / norm, qz / norm, qw / norm

    @staticmethod
    def _quat_to_euler(qx: float, qy: float, qz: float, qw: float):
        """Convert ENU/FLU quaternion to (roll, pitch, yaw) in radians."""
        sinr_cosp = 2.0 * (qw * qx + qy * qz)
        cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (qw * qy - qz * qx)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    def _update_pose(self, x: float, y: float, z: float, qx: float, qy: float, qz: float, qw: float):
        if self.zero_alt_on_first_msg and self.initial_z is None and math.isfinite(z):
            self.initial_z = z
        z_rel = (z - self.initial_z) if (self.zero_alt_on_first_msg and self.initial_z is not None) else z
        if not math.isfinite(z_rel):
            z_rel = 0.0

        nx, ny, nz, nw = self._normalize_quat(float(qx), float(qy), float(qz), float(qw))

        if getattr(self, 'pwm_lift_sim', False):
            cx, cy, cz = self.virt_x, self.virt_y, self.virt_z
        else:
            if self.tilt_translate:
                cx, cy = self.virt_x, self.virt_y
            elif self.follow_position:
                cx = max(-self.max_xy_m, min(self.max_xy_m, float(x) if math.isfinite(x) else 0.0))
                cy = max(-self.max_xy_m, min(self.max_xy_m, float(y) if math.isfinite(y) else 0.0))
            else:
                cx, cy = 0.0, 0.0
            cz = max(0.15, min(10.0, self.base_altitude + z_rel))

        self.px, self.py, self.pz = cx, cy, cz
        self.qx, self.qy, self.qz, self.qw = nx, ny, nz, nw
        self.has_pose = True

    def motor_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 4:
            self.motor_pwms = [float(v) for v in msg.data[:4]]

    def armed_callback(self, msg: Bool):
        self.is_armed = bool(msg.data)

    def compute_pwm_total_thrust(self, pwms, is_armed: bool) -> float:
        """將 H7V1 實機 M1~M4 PWM (µs) 轉換為總推力 (N)"""
        if not is_armed:
            return 0.0
        total = 0.0
        for pwm in list(pwms)[:4]:
            u = max(0.0, min(1.0, (float(pwm) - 1000.0) / 1000.0))
            if u > 0.02:
                total += self.max_motor_thrust_n * (u ** 1.4)
        return total

    def _step_pwm_physics(self, dt: float):
        """依實機 M1~M4 PWM 推力與 BMI270 姿態計算虛擬 3D 升力與空間飛移"""
        g = 9.80665
        roll, pitch, yaw = self._quat_to_euler(self.qx, self.qy, self.qz, self.qw)
        cos_tilt = max(0.35, math.cos(roll) * math.cos(pitch))
        thrust = self.compute_pwm_total_thrust(self.motor_pwms, self.is_armed)

        az = (thrust * cos_tilt) / self.drone_mass_kg - g - 1.6 * self.virt_vz
        self.virt_vz += az * dt
        self.virt_z += self.virt_vz * dt
        if self.virt_z <= self.base_altitude:
            self.virt_z = self.base_altitude
            if self.virt_vz < 0.0:
                self.virt_vz = 0.0
        elif self.virt_z >= 8.0:
            self.virt_z = 8.0
            self.virt_vz = min(0.0, self.virt_vz)

        in_air = (self.virt_z > self.base_altitude + 0.02) or (thrust > self.drone_mass_kg * g * 1.02)
        if in_air and self.is_armed:
            # 機體 FLU 推力在水平面的投影加速度: pitch>0(低頭向前) -> +ax_body, roll>0(右傾) -> -ay_body
            ax_body = (thrust / self.drone_mass_kg) * math.sin(pitch)
            ay_body = -(thrust / self.drone_mass_kg) * math.sin(roll)
            cy, sy = math.cos(yaw), math.sin(yaw)
            ax_world = ax_body * cy - ay_body * sy - 1.2 * self.virt_vx
            ay_world = ax_body * sy + ay_body * cy - 1.2 * self.virt_vy
            self.virt_vx += ax_world * dt
            self.virt_vy += ay_world * dt
        else:
            self.virt_vx *= max(0.0, 1.0 - 8.0 * dt)
            self.virt_vy *= max(0.0, 1.0 - 8.0 * dt)

        self.virt_x = max(-self.max_xy_m, min(self.max_xy_m, self.virt_x + self.virt_vx * dt))
        self.virt_y = max(-self.max_xy_m, min(self.max_xy_m, self.virt_y + self.virt_vy * dt))
        self.px, self.py, self.pz = self.virt_x, self.virt_y, self.virt_z

    def _publish_synthetic_sensors(self):
        """發布與數位孿生同步的合成 VIO / GPS / 測距感測器話題，供橋接器注入實體 H7V1 EKF3"""
        now_msg = self.get_clock().now().to_msg()
        z_rel = max(0.0, self.pz - self.base_altitude)

        if getattr(self, 'pwm_lift_sim', False) or getattr(self, 'tilt_translate', False):
            twin_odom = Odometry()
            twin_odom.header.stamp = now_msg
            twin_odom.header.frame_id = 'odom'
            twin_odom.child_frame_id = 'base_link'
            twin_odom.pose.pose.position.x = float(self.px)
            twin_odom.pose.pose.position.y = float(self.py)
            twin_odom.pose.pose.position.z = float(z_rel)
            twin_odom.pose.pose.orientation.x = float(self.qx)
            twin_odom.pose.pose.orientation.y = float(self.qy)
            twin_odom.pose.pose.orientation.z = float(self.qz)
            twin_odom.pose.pose.orientation.w = float(self.qw)
            twin_odom.twist.twist.linear.x = float(self.virt_vx)
            twin_odom.twist.twist.linear.y = float(self.virt_vy)
            twin_odom.twist.twist.linear.z = float(self.virt_vz)
            if hasattr(self, 'twin_odom_pub'):
                self.twin_odom_pub.publish(twin_odom)

            tf_msg = TransformStamped()
            tf_msg.header.stamp = now_msg
            tf_msg.header.frame_id = 'odom'
            tf_msg.child_frame_id = 'base_link'
            tf_msg.transform.translation.x = float(self.px)
            tf_msg.transform.translation.y = float(self.py)
            tf_msg.transform.translation.z = float(self.pz)
            tf_msg.transform.rotation.x = float(self.qx)
            tf_msg.transform.rotation.y = float(self.qy)
            tf_msg.transform.rotation.z = float(self.qz)
            tf_msg.transform.rotation.w = float(self.qw)
            if hasattr(self, 'tf_pub'):
                self.tf_pub.publish(TFMessage(transforms=[tf_msg]))

        if self.publish_synth_vio:
            odom = Odometry()
            odom.header.stamp = now_msg
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = float(self.px)
            odom.pose.pose.position.y = float(self.py)
            odom.pose.pose.position.z = float(z_rel)
            odom.pose.pose.orientation.x = float(self.qx)
            odom.pose.pose.orientation.y = float(self.qy)
            odom.pose.pose.orientation.z = float(self.qz)
            odom.pose.pose.orientation.w = float(self.qw)
            odom.twist.twist.linear.x = float(self.virt_vx)
            odom.twist.twist.linear.y = float(self.virt_vy)
            odom.twist.twist.linear.z = float(self.virt_vz)
            self.vision_odom_pub.publish(odom)

        if self.publish_synth_gps and (self._synth_tick % 6 == 0):
            r_earth = 6378137.0
            lat = self.home_lat + math.degrees(self.py / r_earth)
            lon = self.home_lon + math.degrees(self.px / (r_earth * max(0.1, math.cos(math.radians(self.home_lat)))))
            fix = NavSatFix()
            fix.header.stamp = now_msg
            fix.header.frame_id = 'gps_link'
            fix.latitude = float(lat)
            fix.longitude = float(lon)
            fix.altitude = float(self.home_alt_m + z_rel)
            self.synth_gps_pub.publish(fix)

        if self.publish_synth_rangefinder and (self._synth_tick % 2 == 0):
            rng = Float64()
            rng.data = float(max(0.05, z_rel + 0.05))
            self.synth_rng_pub.publish(rng)

        self._synth_tick += 1

    def pose_callback(self, msg: PoseStamped):
        self.using_primary_pose = True
        p = msg.pose.position
        q = msg.pose.orientation
        self._update_pose(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    def odom_callback(self, msg: Odometry):
        if self.using_primary_pose:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._update_pose(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    def sync_step(self):
        if not self.has_pose:
            return

        now = time.monotonic()
        dt = (now - self.last_step_time) if self.last_step_time is not None else (1.0 / self.update_rate_hz)
        dt = max(0.0, min(0.1, dt))
        self.last_step_time = now

        if self.pwm_lift_sim:
            self._step_pwm_physics(dt)
        elif self.tilt_translate:
            roll, pitch, yaw = self._quat_to_euler(self.qx, self.qy, self.qz, self.qw)
            pitch_eff = (pitch - math.copysign(self.tilt_deadzone_rad, pitch)) if abs(pitch) > self.tilt_deadzone_rad else 0.0
            roll_eff = (roll - math.copysign(self.tilt_deadzone_rad, roll)) if abs(roll) > self.tilt_deadzone_rad else 0.0

            vx_body = self.tilt_speed_mps * math.sin(pitch_eff)
            vy_body = -self.tilt_speed_mps * math.sin(roll_eff)
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            vx_world = vx_body * cos_y - vy_body * sin_y
            vy_world = vx_body * sin_y + vy_body * cos_y
            self.virt_vx, self.virt_vy, self.virt_vz = vx_world, vy_world, 0.0

            self.virt_x = max(-self.max_xy_m, min(self.max_xy_m, self.virt_x + vx_world * dt))
            self.virt_y = max(-self.max_xy_m, min(self.max_xy_m, self.virt_y + vy_world * dt))
            self.px = self.virt_x
            self.py = self.virt_y

        self._publish_synthetic_sensors()

        if self.headless and not self.client.service_is_ready():
            return
        if self.in_flight:
            return
        if not self.client.service_is_ready():
            if not self._waiting_srv_logged:
                self.get_logger().info(f'⏳ 等待 Gazebo Pose 服務就緒 ({self.service_name})...')
                self._waiting_srv_logged = True
            return

        req = SetEntityPose.Request()
        req.entity = Entity(name=self.model_name, type=Entity.MODEL)
        req.pose.position.x = self.px
        req.pose.position.y = self.py
        req.pose.position.z = self.pz
        req.pose.orientation.x = self.qx
        req.pose.orientation.y = self.qy
        req.pose.orientation.z = self.qz
        req.pose.orientation.w = self.qw

        self.in_flight = True
        fut = self.client.call_async(req)
        fut.add_done_callback(self._on_pose_response)

    def _focus_gui_camera(self, target_x: float, target_y: float, target_z: float):
        """將 Gazebo GUI 鏡頭自動對焦至 15cm 微型機身斜上方近景，避免預設 (-6, 0, 6) 視角過遠"""
        cam_x = target_x - 0.45
        cam_y = target_y - 0.35
        cam_z = target_z + 0.40
        req = (
            f'pose: {{ position: {{ x: {cam_x:.3f} y: {cam_y:.3f} z: {cam_z:.3f} }} '
            f'orientation: {{ x: -0.09 y: 0.22 z: 0.34 w: 0.91 }} }}'
        )
        for _ in range(4):
            try:
                res = subprocess.run(
                    [
                        'gz', 'service', '-s', '/gui/move_to/pose',
                        '--reqtype', 'gz.msgs.GUICamera',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '1500',
                        '--req', req,
                    ],
                    capture_output=True,
                    text=True,
                    timeout=3.0,
                )
                if res.returncode == 0 and 'true' in res.stdout.lower():
                    return
            except Exception:
                pass
            time.sleep(0.8)

    def _on_pose_response(self, fut):
        self.in_flight = False
        try:
            res = fut.result()
            if res and res.success and not self.synced_once:
                self.synced_once = True
                self.get_logger().info(
                    f'✅ Gazebo 3D 數位孿生模型 ({self.model_name}) 已與 H7V1 姿態即時連動！'
                )
                if self.auto_focus_camera and not self.headless:
                    threading.Thread(
                        target=self._focus_gui_camera,
                        args=(self.px, self.py, self.pz),
                        daemon=True,
                    ).start()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = GazeboH7V1Twin()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
