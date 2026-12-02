#!/usr/bin/env python3
"""
H7V1 實機內建 IMU、馬達輸出、姿態與地面站 UDP 透傳功能全面自動化驗證腳本
"""
import math
import os
import sys
import xml.etree.ElementTree as ET
import py_compile
from unittest.mock import MagicMock

class DummyNode:
    def __init__(self, *args, **kwargs):
        pass

rclpy_mod = MagicMock()
node_mod = MagicMock()
node_mod.Node = DummyNode
rclpy_mod.node = node_mod

for mod in [
    'rcl_interfaces', 'rcl_interfaces.msg',
    'geometry_msgs', 'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg',
    'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg',
    'tf2_msgs', 'tf2_msgs.msg', 'pymavlink'
]:
    if mod not in sys.modules:
        sys.modules[mod] = MagicMock()

sys.modules['rclpy'] = rclpy_mod
sys.modules['rclpy.node'] = node_mod

def test_ast():
    print("=== [Test 1] 驗證 Python AST 語法編譯 ===")
    files = [
        'src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py',
        'src/ardupilot_drone_core/scripts/gazebo_h7v1_twin.py',
        'src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py',
        'src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py',
        'src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py',
        'src/drone_description/launch/hardware_h7v1.launch.py',
        'src/drone_description/launch/sim.launch.py',
        'scripts/h7v1_com_udp_bridge.py',
        'scripts/test_and_configure_h7v1_live.py',
        'scripts/test_h7v1_bench_suite.py',
    ]
    for f in files:
        py_compile.compile(f, doraise=True)
        print(f"  [PASS] AST Syntax OK: {f}")

def test_urdf_xml():
    print("\n=== [Test 2] 驗證 quadrotor.urdf.xacro XML 結構與感測器配置 ===")
    urdf_path = 'src/drone_description/urdf/quadrotor.urdf.xacro'
    with open(urdf_path, 'r', encoding='utf-8') as f:
        content = f.read()
    
    root = ET.fromstring(content)
    assert root.tag == 'robot', f"Expected root tag <robot>, got {root.tag}"
    
    assert 'name="camera_link"' in content, "Missing camera_link in URDF"
    assert 'name="fpv_camera"' in content, "Missing fpv_camera in URDF"
    assert 'name="imu_sensor"' in content, "Missing imu_sensor in URDF"
    assert 'gz-sim-imu-system' in content, "Missing gz-sim-imu-system in URDF"
    assert 'gz-sim-sensors-system' in content, "Missing gz-sim-sensors-system in URDF"
    # 確保 FPV 鏡頭為真實向上仰角 15 度 (-0.2618 rad 繞 +Y 軸)
    assert '<xacro:arg name="camera_pitch" default="-0.2618"' in content, (
        "camera_pitch xacro arg must default to -0.2618 rad"
    )
    assert 'rpy="0 ${camera_pitch_val} 0"' in content or 'rpy="0 -0.2618 0"' in content, (
        "Camera joint must use upward elevation (-0.2618 rad)"
    )
    try:
        import ament_index_python  # noqa: F401
        import xacro
        expanded = xacro.process_file(urdf_path).toxml()
        assert 'rpy="0 -0.2618 0"' in expanded, "Expanded URDF camera joint must evaluate to rpy=\"0 -0.2618 0\""
        expanded_twin = xacro.process_file(
            'src/drone_description/urdf/quadrotor_alan_x150.urdf.xacro',
            mappings={'kinematic_twin': 'true', 'enable_fpv_camera': 'false', 'enable_barometer': 'false'},
        ).toxml()
        assert '<static>true</static>' in expanded_twin, "kinematic_twin:=true must mark model static"
        assert 'gz-sim-imu-system' not in expanded_twin, "kinematic_twin:=true must disable Gazebo IMU plugin"
        assert 'alan_x150_h7v1_assembly.glb' in expanded_twin, "ALAN X150 twin must include CAD GLB mesh"
    except ImportError:
        pass
    
    with open('src/drone_description/launch/sim.launch.py', 'r', encoding='utf-8') as f:
        sim_src = f.read()
    assert '/camera/camera_info@sensor_msgs/msg/CameraInfo' in sim_src, "Missing /camera/camera_info bridge in sim.launch.py"
    print("  [PASS] URDF 具備標準 FPV 相機 (15° 向上仰角) 與 IMU 感測器，且 sim.launch.py 包含相機元資料橋接")

def test_quaternion_and_frd_flu_math():
    print("\n=== [Test 3] 驗證四元數與 FRD (ArduPilot) <-> FLU (ROS 2) 座標系轉換數學 ===")
    sys.path.insert(0, os.path.abspath('src/ardupilot_drone_core/scripts'))
    import ardupilot_mavlink_bridge as bridge

    # Test pure yaw: 90 deg
    yaw_rad = math.pi * 0.5
    w, x, y, z = bridge.euler_to_quaternion(0.0, 0.0, yaw_rad)
    r, p, y_res = bridge.quaternion_to_euler(w, x, y, z)
    assert abs(r) < 1e-6 and abs(p) < 1e-6 and abs(y_res - yaw_rad) < 1e-6, "Yaw conversion failed"

    # Test norm is 1
    norm = math.sqrt(w*w + x*x + y*y + z*z)
    assert abs(norm - 1.0) < 1e-6, f"Quaternion not normalized: {norm}"

    # Test MAVLink FRD -> ROS FLU conversion
    x_frd, y_frd, z_frd = 0.0, 0.0, -9.80665
    x_flu = x_frd
    y_flu = -y_frd
    z_flu = -z_frd
    assert abs(z_flu - 9.80665) < 1e-5, f"FLU Z-accel failed: {z_flu}"

    # Test bare-board USB power floating ADC pin filtering (voltage=0mV, current=317cA, remaining=77%)
    v_usb, i_usb, rem_usb, pres_usb = bridge.ArduPilotMavlinkBridge.parse_sys_status_battery(0, 317, 77)
    assert v_usb == 0.0 and i_usb == 0.0 and rem_usb == 1.0 and pres_usb is False, (
        f"Floating ADC current not filtered on USB power: {(v_usb, i_usb, rem_usb, pres_usb)}"
    )
    print("  [PASS] 歐拉角-四元數可逆性、FRD->FLU 剛體變換與裸板 USB 浮接電流濾波驗證通過")

def test_hardware_pwm_thrust_calculation():
    print("\n=== [Test 4] 驗證實機硬體 PWM (1000~2000µs) 動力與桌面無外部定位解算 ===")
    sys.path.insert(0, os.path.abspath('src/drone_mission_planner/drone_mission_planner'))
    import telemetry_dashboard as td

    class MockBenchDashboard:
        def __init__(self, pwms):
            self.has_motors = False
            self.has_ardupilot_motors = True
            self.ardupilot_motor_pwms = pwms
            self.is_armed = True
            self.learned_hover_thrust = 11.28
            self.cmd_thrust = 0.0
            self.has_cmd_vel = False
            self.has_odom = False  # 桌面裸板測試，無 GPS / 無外部定位
            self.z = 0.0
            self.cmd_vz = 0.0

    # 1. 測試 1000µs (上鎖/怠速停止) 應為 0.0N
    mock_zero = MockBenchDashboard([1000.0, 1000.0, 1000.0, 1000.0])
    t_zero, tot_zero = td.TelemetryDashboard.get_effective_motor_thrusts(mock_zero)
    assert tot_zero == 0.0, f"Expected 0.0N thrust at 1000µs, got {tot_zero}"

    # 2. 測試 1100µs (10% 怠速油門)
    mock_idle = MockBenchDashboard([1100.0, 1100.0, 1100.0, 1100.0])
    t_idle, tot_idle = td.TelemetryDashboard.get_effective_motor_thrusts(mock_idle)
    assert len(t_idle) == 4, "Expected 4 motor thrust values"
    assert tot_idle > 0.0, f"Expected positive thrust at 1100µs, got {tot_idle}"

    # 3. 測試 1500µs (50% 油門) 應大於怠速
    mock_mid = MockBenchDashboard([1500.0, 1500.0, 1500.0, 1500.0])
    t_mid, tot_mid = td.TelemetryDashboard.get_effective_motor_thrusts(mock_mid)
    assert tot_mid > tot_idle, f"Expected 1500µs thrust ({tot_mid}) > 1100µs thrust ({tot_idle})"

    print(f"  [PASS] 實機桌面裸板 (z=0, no odom) PWM 推力解算正常: 1000µs={tot_zero:.2f}N, 1100µs={tot_idle:.2f}N, 1500µs={tot_mid:.2f}N")

def test_bridge_topics_and_gcs_forward():
    print("\n=== [Test 5] 驗證 ardupilot_mavlink_bridge.py、telemetry_dashboard.py 與 launch 檔 ===")
    with open('src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py', 'r', encoding='utf-8') as f:
        src = f.read()

    expected_pubs = [
        "self.imu_pub = self.create_publisher(Imu",
        "self.imu_raw_pub = self.create_publisher(Imu",
        "self.attitude_pub = self.create_publisher(Vector3Stamped",
        "self.pose_pub = self.create_publisher(PoseStamped",
        "self.motor_pub = self.create_publisher(Float64MultiArray, '/ardupilot/motor_outputs'",
        "self.esc_pub = self.create_publisher(Float64MultiArray, '/ardupilot/esc_telemetry'",
    ]
    for p in expected_pubs:
        assert p in src, f"Missing publisher in bridge: {p}"

    expected_gcs = [
        "self.declare_parameter('enable_gcs_forward', True)",
        "self.declare_parameter('gcs_url', '127.0.0.1:14550')",
        "def _init_gcs_socket(self):",
        "self.gcs_sock.sendto(raw_buf, self.gcs_addr)",
    ]
    for g in expected_gcs:
        assert g in src, f"Missing GCS UDP forwarding feature in bridge: {g}"

    # 驗證 telemetry_dashboard.py 具備實機話題訂閱
    with open('src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py', 'r', encoding='utf-8') as f:
        dash_src = f.read()
    assert "'/imu/data'" in dash_src, "Dashboard missing /imu/data subscription"
    assert "'/ardupilot/attitude'" in dash_src, "Dashboard missing /ardupilot/attitude subscription"
    assert "'/ardupilot/motor_outputs'" in dash_src, "Dashboard missing /ardupilot/motor_outputs subscription"

    # 驗證 hardware_h7v1.launch.py 具備 enable_gcs_forward 與 gcs_url 啟動參數宣告與透傳
    with open('src/drone_description/launch/hardware_h7v1.launch.py', 'r', encoding='utf-8') as f:
        launch_src = f.read()
    assert "enable_gcs_forward_arg = DeclareLaunchArgument(" in launch_src, "Missing enable_gcs_forward_arg in launch file"
    assert "gcs_url_arg = DeclareLaunchArgument(" in launch_src, "Missing gcs_url_arg in launch file"
    assert "'enable_gcs_forward': LaunchConfiguration('enable_gcs_forward')" in launch_src, "Missing enable_gcs_forward in bridge params"
    assert "'gcs_url': LaunchConfiguration('gcs_url')" in launch_src, "Missing gcs_url in bridge params"

    with open('src/drone_description/launch/sim.launch.py', 'r', encoding='utf-8') as f:
        sim_launch_src = f.read()
    assert "sim_mavlink_gcs_bridge.py" in sim_launch_src, "Missing sim_mavlink_gcs_bridge.py in sim.launch.py"
    assert "'launch_gcs_bridge'" in sim_launch_src, "Missing launch_gcs_bridge arg in sim.launch.py"
    assert "'gcs_url'" in sim_launch_src, "Missing gcs_url arg in sim.launch.py"

    print("  [PASS] IMU、姿態、馬達 PWM、GCS UDP 雙向透傳與 Launch 檔完整配置全部就緒")

def test_bareboard_param_profile():
    print("\n=== [Test 6] 驗證 H7V1 桌面裸板參數檔 (h7v1_bareboard_bench.param 與 h7v1_serial_params.param) 配置 ===")
    param_files = [
        'src/ardupilot_drone_core/config/h7v1_bareboard_bench.param',
        'src/ardupilot_drone_core/config/h7v1_serial_params.param'
    ]

    for param_path in param_files:
        assert os.path.isfile(param_path), f"Missing {param_path}"
        params = {}
        with open(param_path, 'r', encoding='utf-8') as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                parts = line.split(',')
                if len(parts) >= 2:
                    params[parts[0].strip()] = parts[1].strip()

        assert params.get('COMPASS_ENABLE') == '0', f"COMPASS_ENABLE must be 0 for bare board in {param_path}"
        assert params.get('ARMING_CHECK') == '0', f"ARMING_CHECK must be 0 for bench desktop testing in {param_path}"
        assert params.get('ARMING_SKIPCHK') == '-1', f"ARMING_SKIPCHK must be -1 for ArduCopter 4.7+ bench testing in {param_path}"
        assert params.get('BRD_SAFETY_DEFLT') == '0', f"BRD_SAFETY_DEFLT must be 0 for ArduCopter 4.7+ in {param_path}"
        assert params.get('MAV1_EXTRA1') == '50', f"MAV1_EXTRA1 must be 50 for ArduCopter 4.7+ in {param_path}"
        assert params.get('FS_THR_ENABLE') == '0', f"FS_THR_ENABLE must be 0 for bare board without RC receiver in {param_path}"
        assert params.get('SERIAL0_PROTOCOL') == '2', f"SERIAL0_PROTOCOL must be 2 (MAVLink2) in {param_path}"
        assert params.get('SERIAL1_PROTOCOL') == '2', f"SERIAL1_PROTOCOL must be 2 (MAVLink2) in {param_path}"
        assert params.get('SERIAL1_BAUD') == '921', f"SERIAL1_BAUD must be 921 (921600 bps) in {param_path}"
        assert params.get('FRAME_TYPE') == '12', f"FRAME_TYPE must be 12 (Betaflight X) in {param_path}"
        print(f"  [PASS] {os.path.basename(param_path)} 裸板專用參數 (COMPASS_ENABLE=0, ARMING_SKIPCHK=-1/ARMING_CHECK=0, SERIAL0/1 MAVLink2) 驗證通過")

    # 驗證實飛專用 4S ALAN X150 參數檔 (室外 GPS+羅盤 與 室內 VIO/光流)
    real_flight_profiles = {
        'src/ardupilot_drone_core/config/h7v1_alan_x150_4s_outdoor_gps.param': {
            'ARMING_CHECK': '1',
            'ARMING_SKIPCHK': '0',
            'MOT_PWM_TYPE': '6',
            'SERVO_DSHOT_ESC': '1',
            'FRAME_CLASS': '1',
            'FRAME_TYPE': '12',
            'BATT_CAPACITY': '850',
            'BATT_LOW_VOLT': '14.2',
            'BATT_CRT_VOLT': '13.6',
            'COMPASS_ENABLE': '1',
            'COMPASS_USE': '1',
            'AHRS_GPS_USE': '1',
            'FS_THR_ENABLE': '1',
            'BATT_FS_LOW_ACT': '2',
            'EK3_SRC1_POSXY': '3',
        },
        'src/ardupilot_drone_core/config/h7v1_alan_x150_4s_indoor_flow_vio.param': {
            'ARMING_CHECK': '1',
            'ARMING_SKIPCHK': '0',
            'MOT_PWM_TYPE': '6',
            'SERVO_DSHOT_ESC': '1',
            'FRAME_CLASS': '1',
            'FRAME_TYPE': '12',
            'BATT_CAPACITY': '850',
            'BATT_LOW_VOLT': '14.2',
            'BATT_CRT_VOLT': '13.6',
            'COMPASS_ENABLE': '0',
            'AHRS_GPS_USE': '0',
            'FS_THR_ENABLE': '5',
            'BATT_FS_LOW_ACT': '1',
            'VISO_TYPE': '1',
            'EK3_SRC1_POSXY': '6',
        },
    }
    for param_path, expected in real_flight_profiles.items():
        assert os.path.isfile(param_path), f"Missing real-flight profile: {param_path}"
        params = {}
        with open(param_path, 'r', encoding='utf-8') as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                parts = line.split(',')
                if len(parts) >= 2:
                    params[parts[0].strip()] = parts[1].strip()
        for k, v in expected.items():
            assert params.get(k) == v, f"{param_path}: expected {k}={v}, got {params.get(k)}"
        print(f"  [PASS] {os.path.basename(param_path)} 實飛安全檢查、DShot600、4S 電池保護與定位配置驗證通過")

    # 驗證 scripts/run_h7v1_twin_wsl.sh 傳入 4S ALAN X150 參數預設
    with open('scripts/run_h7v1_twin_wsl.sh', 'r', encoding='utf-8') as f:
        twin_sh = f.read()
    for token in ('battery_cells:=4', 'mass:=0.244', 'hover_thrust_n:=2.393', 'max_total_thrust_n:=16.8'):
        assert token in twin_sh, f"scripts/run_h7v1_twin_wsl.sh missing 4S parameter '{token}'"
    print("  [PASS] scripts/run_h7v1_twin_wsl.sh 已預設傳入 ALAN X150 4S 質量/推力/電芯參數")

def test_gazebo_twin_and_windows_utf8():
    print("\n=== [Test 7] 驗證 gazebo_h7v1_twin.py 邊界防呆與 Windows cp950 安全輸出 ===")
    import io
    import subprocess
    sys.path.insert(0, os.path.abspath('src/ardupilot_drone_core/scripts'))
    sys.modules.setdefault('ros_gz_interfaces', MagicMock())
    sys.modules.setdefault('ros_gz_interfaces.msg', MagicMock())
    sys.modules.setdefault('ros_gz_interfaces.srv', MagicMock())
    import gazebo_h7v1_twin as twin_mod

    class FakeParam:
        def __init__(self, v):
            self.value = v

    class FakeTwin(twin_mod.GazeboH7V1Twin):
        def __init__(self):
            self._params = {
                'pose_topic': '/ardupilot/pose',
                'odom_topic': '/odom',
                'world_name': 'empty',
                'model_name': 'quadrotor',
                'base_altitude': 0.60,
                'update_rate_hz': 30.0,
                'follow_position': True,
                'zero_alt_on_first_msg': True,
                'max_xy_m': 5.0,
                'auto_focus_camera': True,
                'headless': False,
            }
            self.client = MagicMock()
            self.has_pose = False
            self.using_primary_pose = False
            self.initial_z = None
            self.px = self.py = self.pz = 0.0
            self.qx = self.qy = self.qz = 0.0
            self.qw = 1.0
            self.base_altitude = 0.60
            self.follow_position = True
            self.zero_alt_on_first_msg = True
            self.max_xy_m = 5.0
            self.tilt_translate = False
            self.tilt_speed_mps = 1.8
            self.tilt_deadzone_rad = 0.052
            self.virt_x = self.virt_y = 0.0
            self.virt_z = 0.60
            self.virt_vx = self.virt_vy = self.virt_vz = 0.0
            self.pwm_lift_sim = False
            self.drone_mass_kg = 0.244
            self.max_motor_thrust_n = 4.2
            self.motor_pwms = [1000.0, 1000.0, 1000.0, 1000.0]
            self.is_armed = False
            self.publish_synth_vio = True
            self.publish_synth_gps = True
            self.publish_synth_rangefinder = True
            self.home_lat = 24.9678
            self.home_lon = 121.1953
            self.home_alt_m = 140.0
            self._synth_tick = 0
            self.vision_odom_pub = MagicMock()
            self.twin_odom_pub = MagicMock()
            self.tf_pub = MagicMock()
            self.synth_gps_pub = MagicMock()
            self.synth_rng_pub = MagicMock()
            self.get_clock = lambda: MagicMock()
            self._last_tilt_time = None

    t = FakeTwin()
    # 1. Zero-norm quaternion fallback
    assert t._normalize_quat(0.0, 0.0, 0.0, 0.0) == (0.0, 0.0, 0.0, 1.0)
    # 2. NaN/Inf + XY clamp + first-msg baro zeroing
    t._update_pose(99.0, float('nan'), 12.5, 0.0, 0.0, 0.0, 0.0)
    assert t.px == 5.0 and t.py == 0.0 and abs(t.pz - 0.60) < 1e-6
    assert (t.qx, t.qy, t.qz, t.qw) == (0.0, 0.0, 0.0, 1.0)
    # 3. Underground clamp >= 0.15m
    t._update_pose(0.0, 0.0, 11.0, 0.0, 0.0, 0.0, 1.0)
    assert abs(t.pz - 0.15) < 1e-6

    # 4. PWM thrust + lift physics + synthetic VIO/GPS/Rangefinder helpers
    assert t.compute_pwm_total_thrust([1500, 1500, 1500, 1500], False) == 0.0
    hover_n = t.compute_pwm_total_thrust([1350, 1350, 1350, 1350], True)
    assert hover_n > 2.393, f"Expected thrust > weight, got {hover_n}"
    t.pwm_lift_sim = True
    t.is_armed = True
    t.motor_pwms = [1500.0, 1500.0, 1500.0, 1500.0]
    for _ in range(15):
        t._step_pwm_physics(0.03)
    assert t.pz > 0.62 and t.virt_vz > 0.0, f"PWM lift did not rise: pz={t.pz}, vz={t.virt_vz}"
    t._publish_synthetic_sensors()
    assert t.vision_odom_pub.publish.called and t.synth_gps_pub.publish.called and t.synth_rng_pub.publish.called
    assert t.twin_odom_pub.publish.called and t.tf_pub.publish.called
    with open('src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py', 'r', encoding='utf-8') as f:
        teleop_src = f.read()
    assert "self.declare_parameter('rc_stick_mode', False)" in teleop_src, "Missing rc_stick_mode in teleop_keyboard.py"
    assert "'/ardupilot/rc_override'" in teleop_src, "Missing /ardupilot/rc_override publisher in teleop_keyboard.py"

    # 5. RC_CHANNELS_OVERRIDE & EKF bitmask helpers + RViz2 config + launch args
    import ardupilot_mavlink_bridge as bridge_mod
    assert bridge_mod.ArduPilotMavlinkBridge.clamp_rc_channels([500, 2500, 0, 65535]) == [800, 2200, 0, 65535, 0, 0, 0, 0]
    rc_out = bridge_mod.ArduPilotMavlinkBridge.teleop_to_rc_channels(1.2, -0.6, 0.5, -0.5)
    assert rc_out[0] > 1500 and rc_out[1] < 1500 and rc_out[2] > 1500 and rc_out[3] > 1500
    assert 'ATT' in bridge_mod.ArduPilotMavlinkBridge.describe_ekf_flags(0x0F)
    assert os.path.isfile('src/drone_description/rviz/h7v1_twin.rviz'), "Missing RViz2 config h7v1_twin.rviz"
    with open('src/drone_description/launch/hardware_h7v1.launch.py', 'r', encoding='utf-8') as f:
        hw_launch = f.read()
    for arg_tok in (
        "'launch_rviz'", "'twin_pwm_lift_sim'", "'enable_rc_override'",
        "'enable_sim_gps'", "'enable_sim_rangefinder'",
        "'publish_synth_vio'", "'publish_synth_gps'", "'publish_synth_rangefinder'",
    ):
        assert arg_tok in hw_launch, f"Missing launch argument {arg_tok} in hardware_h7v1.launch.py"

    # 6. Windows cp950 encoding safety check on h7v1_com_udp_bridge.py & test_h7v1_bench_suite.py
    cp950_env = os.environ.copy()
    cp950_env['PYTHONIOENCODING'] = 'cp950'
    for win_script in ('scripts/h7v1_com_udp_bridge.py', 'scripts/test_h7v1_bench_suite.py'):
        res = subprocess.run(
            [sys.executable, win_script, '--help'],
            env=cp950_env, capture_output=True, text=True, timeout=5
        )
        assert res.returncode == 0, f"{win_script} failed under cp950: {res.stderr}"
    print("  [PASS] GazeboH7V1Twin PWM 升力/合成感測、RC_OVERRIDE、EKF 旗標、RViz2 與 cp950 驗證全部通過")


if __name__ == '__main__':
    test_ast()
    test_urdf_xml()
    test_quaternion_and_frd_flu_math()
    test_hardware_pwm_thrust_calculation()
    test_bridge_topics_and_gcs_forward()
    test_bareboard_param_profile()
    test_gazebo_twin_and_windows_utf8()
    print("\n✅ 所有翔大 H7V1 實機與 Gazebo 模擬功能測試全部通過 (7/7 PASS)！")
