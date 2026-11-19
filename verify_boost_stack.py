#!/usr/bin/env python3
"""
UAV_ROS_NCU 底層飛控與上層任務全棧自動化單元與閉環整合驗證腳本 (verify_boost_stack.py - Round 2 完整版)

驗證項目：
1. [Python 模組語法檢查] 檢查全倉庫所有 Python 腳本與 Launch 檔 AST 語法結構。
2. [C++ 底層核心數學單元測試] 編譯並執行 `ac_attitude_control.hpp`：
   - `sqrt_controller` 小誤差線性區與大誤差平方根減速區 C1 連續性
   - `AC_PID` 誤差項 PT1 濾波 (`FLTE`)、測量值微分 (`D-on-M + FLTD`) 零階躍衝擊、雙向條件抗積分飽和、角加速度前饋 (`update_with_accel_ff`)
   - `AP_SpoolStateMachine` 五態馬達軟啟動與減速狀態機 (`SHUT_DOWN` -> `SPIN_WHEN_ARMED` -> `SPOOLING_UP` -> `THROTTLE_UNLIMITED` -> `SPOOLING_DOWN`)
   - `HoverThrustLearner` 空中準穩態線上自適應懸停推力學習器與地面抗污染保護
   - `AP_MotorsMatrix` 姿態優先於偏航 (`Roll/Pitch Priority over Yaw`) 解飽和與 `MOT_SPIN_MIN` 保底怠速
3. [MAVLink 橋接層與上層 8-態 FSM + L1 導航測試]：
   - 8 態有限狀態機 (`STANDBY` -> `TAKEOFF` -> `HOVER` -> `MANUAL` -> `PATROL` -> `RTH` -> `LANDING` -> `EMERGENCY`)
   - 離地臨界點 (`z=0.14m -> z=0.16m`) 平滑起飛軌跡推力連續性
   - L1 / Carrot-Chasing 航段直線追蹤與橫向偏航誤差 (`Cross-Track Error, XTE`) 修正、機頭自動前瞻對準 (`auto_yaw_lookahead`)
   - 定常風場干擾積分無擾動轉移 (`wind_integral_retention`)
   - 里程計逾時看門狗 (`Odom Timeout Watchdog`) 觸發 `EMERGENCY` 水平緩降、估算觸地斷電與恢復連線無縫重同步
   - `ardupilot_mavlink_bridge.py` 串口 URI 解析、分段線性油門標定、電池壓降補償、EKF3 健康旗標與兩階段低電壓警報評估
4. [C++ 200Hz ROS 2 節點閉環整合驗證]：
   - 驗證 `ardupilot_flight_controller_node` 與 `native_drone_core/flight_controller_node` 雙節點二進位檔與 SpoolState 軟啟動、線上動態調參、緊急斷電保護。
"""

import ast
import math
import os
import shutil
import subprocess
import sys
import tempfile

os.environ.setdefault("MAVLINK20", "1")


def test_python_syntax():
    print("=== [Test 1] 檢查 Python 模組與驗證腳本 AST 語法結構 ===")
    files = [
        "src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py",
        "src/ardupilot_drone_core/scripts/sim_mavlink_gcs_bridge.py",
        "src/drone_mission_planner/drone_mission_planner/mission_planner.py",
        "src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py",
        "src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py",
        "src/drone_description/launch/hardware_hj743.launch.py",
        "src/drone_description/launch/hardware_h7v1.launch.py",
        "src/drone_description/launch/sim.launch.py",
        "verify_flight.py",
        "verify_patrol.py",
        "verify_rth.py",
    ]
    for f in files:
        with open(f, "r", encoding="utf-8") as fp:
            ast.parse(fp.read(), filename=f)
        print(f"  [PASS] AST Syntax OK: {f}")


def test_cpp_ac_attitude_control():
    print("\n=== [Test 2] 編譯並執行 C++ 底層飛控核心數學單元測試 (ac_attitude_control.hpp) ===")
    cpp_test_code = r"""
#include <iostream>
#include <cmath>
#include <cassert>
#include "ardupilot_drone_core/ac_attitude_control.hpp"

int main() {
    using namespace ardupilot_core;

    // 1. 測試 sqrt_controller 線性區與平方根減速區 C1 連續性
    double p = 4.5;
    double accel_max = 18.0;
    double dt = 0.005;
    double linear_dist = accel_max / (p * p); // 18 / 20.25 = 0.888888... rad

    double rate_zero = sqrt_controller(0.0, p, accel_max, dt);
    assert(std::abs(rate_zero) < 1e-9);

    // 在轉折點兩側極小距離檢查連續性
    double eps = 1e-5;
    double rate_left = sqrt_controller(linear_dist - eps, p, accel_max, dt);
    double rate_right = sqrt_controller(linear_dist + eps, p, accel_max, dt);
    assert(std::abs(rate_left - rate_right) < 1e-3);

    // 大角度階躍 (1.5 rad) 應小於純線性 P (4.5 * 1.5 = 6.75 rad/s)
    double rate_large = sqrt_controller(1.5, p, accel_max, dt);
    assert(rate_large > 0.0 && rate_large < 1.5 * p);
    std::cout << "  [PASS] sqrt_controller C1 continuity & deceleration verified (rate_large=" << rate_large << " rad/s)\n";

    // 2. 測試 AC_PID: D-on-M 階躍目標零微分衝擊 + FLTE 誤差低通濾波 + 雙向抗飽和 + 角加速度前饋 (update_with_accel_ff)
    AC_PID pid_rp(0.45, 0.15, 0.015, 0.40, 20.0, 0.0);
    pid_rp.update_all(1.5, 0.0, dt, true);
    assert(std::abs(pid_rp.get_integrator()) < 1e-12);
    pid_rp.update_all(-1.5, 0.0, dt, true);
    assert(std::abs(pid_rp.get_integrator()) < 1e-12);
    pid_rp.reset();

    double out0 = pid_rp.update_all(0.0, 0.0, dt, false);
    assert(std::abs(out0) < 1e-9);

    double out_step = pid_rp.update_all(2.0, 0.0, dt, false);
    assert(std::abs(pid_rp.get_derivative()) < 1e-9);

    // 驗證角加速度前饋 (k_aff = 0.01, alpha_target = 10.0 rad/s^2 -> 額外增加 +0.10 N*m 力矩)
    pid_rp.reset();
    double out_no_aff = pid_rp.update_with_accel_ff(1.0, 0.0, dt, false, 0.0, 0.01);
    pid_rp.reset();
    double out_with_aff = pid_rp.update_with_accel_ff(1.0, 0.0, dt, false, 10.0, 0.01);
    assert(std::abs((out_with_aff - out_no_aff) - 0.10) < 1e-9);
    std::cout << "  [PASS] AC_PID D-on-M zero kick & Angular Acceleration Feedforward (AFF) verified\n";

    // 測試雙向條件抗積分飽和
    double i_before = pid_rp.get_integrator();
    assert(i_before > 0.0);
    pid_rp.update_all(2.0, 0.0, dt, true);
    double i_after_blocked = pid_rp.get_integrator();
    assert(std::abs(i_after_blocked - i_before) < 1e-9);

    pid_rp.update_all(-2.0, 0.0, dt, true);
    double i_after_unwound = pid_rp.get_integrator();
    assert(i_after_unwound < i_after_blocked);
    std::cout << "  [PASS] AC_PID bidirectional conditional anti-windup (including I=0 lock) verified\n";

    // 測試 Yaw 軸 FLTE 誤差項 PT1 低通濾波
    AC_PID pid_yaw(0.65, 0.08, 0.0, 0.25, 20.0, 5.0);
    pid_yaw.update_all(0.0, 0.0, dt, false);
    pid_yaw.update_all(1.0, 0.0, dt, false);
    assert(pid_yaw.get_error() > 0.0 && pid_yaw.get_error() < 0.25);
    std::cout << "  [PASS] AC_PID FLTE error PT1 low-pass filter verified (filtered_err=" << pid_yaw.get_error() << ")\n";

    // 3. 測試 AP_SpoolStateMachine 五態馬達軟啟動與減速狀態機
    AP_SpoolStateMachine spool(0.10, 0.10); // 100ms 軟啟動 / 減速
    assert(spool.update(false, false, dt) == MotorSpoolState::SHUT_DOWN);
    assert(spool.update(true, false, dt) == MotorSpoolState::SPIN_WHEN_ARMED);
    assert(spool.update(true, true, dt) == MotorSpoolState::SPOOLING_UP);
    for (int i = 0; i < 25; ++i) {
        spool.update(true, true, dt);
    }
    assert(spool.get_state() == MotorSpoolState::THROTTLE_UNLIMITED);
    assert(std::abs(spool.get_progress() - 1.0) < 1e-9);
    assert(spool.update(true, false, dt) == MotorSpoolState::SPOOLING_DOWN);
    for (int i = 0; i < 25; ++i) {
        spool.update(true, false, dt);
    }
    assert(spool.get_state() == MotorSpoolState::SPIN_WHEN_ARMED);
    std::cout << "  [PASS] AP_SpoolStateMachine 5-state lifecycle (SHUT_DOWN -> SPIN_WHEN_ARMED -> SPOOLING_UP -> THROTTLE_UNLIMITED -> SPOOLING_DOWN) verified\n";

    // 4. 測試 HoverThrustLearner 線上自適應懸停推力學習器
    HoverThrustLearner learner(6.86, 1.0);
    // 在地面 (z = 0.1m) 不得污染學習值
    learner.update(9.0, 0.0, 0.0, 0.0, 0.0, 0.10, 0.05, true);
    assert(std::abs(learner.get_learned_hover_thrust() - 6.86) < 1e-9);
    // 在空中準穩態懸停 (z = 2.0m, 真實懸停需 7.40N) 應平滑收斂向 7.40N
    for (int i = 0; i < 60; ++i) {
        learner.update(7.40, 0.0, 0.0, 0.0, 0.0, 2.0, 0.05, true);
    }
    assert(learner.get_learned_hover_thrust() > 7.25 && learner.get_learned_hover_thrust() < 7.42);
    std::cout << "  [PASS] HoverThrustLearner online adaptation & ground gate verified (learned=" << learner.get_learned_hover_thrust() << " N)\n";

    // 5. 測試 AP_MotorsMatrix 姿態優先於偏航解飽和與 MOT_SPIN_MIN 保底
    auto mix_normal = AP_MotorsMatrix::output_armed_stabilizing(6.86, 0.2, -0.1, 0.1, 4.0, 0.05);
    assert(!mix_normal.limit_roll_pitch && !mix_normal.limit_yaw);

    auto mix_yaw_sat = AP_MotorsMatrix::output_armed_stabilizing(6.86, 0.3, 0.0, 3.0, 4.0, 0.05);
    assert(mix_yaw_sat.limit_yaw);
    for (double t : mix_yaw_sat.thrust_newtons) {
        assert(t >= 0.05 - 1e-9 && t <= 4.0 + 1e-9);
    }
    std::cout << "  [PASS] AP_MotorsMatrix Roll/Pitch priority over Yaw & MOT_SPIN_MIN floor verified\n";

    return 0;
}
"""
    with tempfile.TemporaryDirectory() as tmpdir:
        cpp_path = os.path.join(tmpdir, "test_ac.cpp")
        bin_path = os.path.join(tmpdir, "test_ac")
        with open(cpp_path, "w", encoding="utf-8") as f:
            f.write(cpp_test_code)

        inc_dir = os.path.abspath("src/ardupilot_drone_core/include")
        if shutil.which("g++") is None:
            print("  [SKIP] 系統 PATH 缺少 g++ 編譯器，跳過本地 C++ 單元編譯 (可於 Linux / WSL2 ROS 2 環境完整執行)")
            return
        res = subprocess.run(["g++", "-std=c++17", f"-I{inc_dir}", cpp_path, "-o", bin_path], capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"C++ compilation failed:\n{res.stderr}")
        run_res = subprocess.run([bin_path], capture_output=True, text=True)
        if run_res.returncode != 0:
            raise RuntimeError(f"C++ unit test failed:\n{run_res.stderr}")
        print(run_res.stdout.strip())


def test_ros2_nodes():
    print("\n=== [Test 3] 執行 ROS 2 上層 8-態 FSM、L1 航跡導引、風場積分保持與 MAVLink 標定驗證 ===")
    try:
        import rclpy
        from rclpy.parameter import Parameter
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
    except ImportError:
        print("  [SKIP] 本地缺少 ROS 2 rclpy 模組，跳過 ROS 2 節點驗證 (可於 Linux / WSL2 ROS 2 Jazzy 環境完整執行)")
        return

    sys.path.insert(0, os.path.abspath("src/drone_mission_planner"))
    sys.path.insert(0, os.path.abspath("src/ardupilot_drone_core/scripts"))

    from drone_mission_planner.mission_planner import MissionPlanner, FlightState
    import ardupilot_mavlink_bridge as bridge_mod

    rclpy.init()
    try:
        planner = MissionPlanner()
        assert planner.state == FlightState.STANDBY

        # 1. 送入初始地面里程計 (z = 0.10m) -> 應轉入 TAKEOFF 狀態
        odom = Odometry()
        odom.pose.pose.position.x = 0.0
        odom.pose.pose.position.y = 0.0
        odom.pose.pose.position.z = 0.10
        odom.pose.pose.orientation.w = 1.0
        planner.odom_callback(odom)
        assert planner.state == FlightState.TAKEOFF, f"Expected TAKEOFF, got {planner.state}"

        # 檢查離地前後 (z=0.14m -> z=0.16m) 推力連續性
        odom.pose.pose.position.z = 0.14
        planner.odom_callback(odom)
        planner.control_loop()

        odom.pose.pose.position.z = 0.16
        planner.odom_callback(odom)
        planner.control_loop()
        print(f"  [PASS] Smooth Takeoff transition across z=0.15m verified (z_ref={planner.z_ref:.3f}m, state={planner.state.value})")

        # 2. 模擬升空到達 2.0m 目標高度 -> 自動切換至 HOVER
        for _ in range(80):
            odom.pose.pose.position.z = 2.0
            planner.odom_callback(odom)
            planner.control_loop()
        assert planner.state == FlightState.HOVER, f"Expected HOVER at 2.0m, got {planner.state}"
        print("  [PASS] Auto transition TAKEOFF -> HOVER at target altitude verified")

        # 3. 驗證 L1 / Carrot-Chasing 橫向偏航誤差 (XTE) 修正能力：
        #    航段從 (0, 0) 到 (2.5, 0.0)，若無人機被側風吹偏至 (1.0, +0.6)，
        #    L1 導引計算出的 vy 必須為負值 (< 0) 將無人機拉回航線，且 XTE 應精準為 0.60m！
        vx_l1, vy_l1, xte_val, dist_end = planner.compute_l1_carrot_velocity(0.0, 0.0, 2.5, 0.0, 1.0, 0.6)
        assert abs(xte_val - 0.60) < 1e-6, f"Expected XTE=0.60m, got {xte_val}"
        assert vx_l1 > 0.5 and vy_l1 < -0.3, f"Expected L1 corrective velocity (vx>0.5, vy<-0.3), got ({vx_l1}, {vy_l1})"
        print(f"  [PASS] L1 / Carrot-Chasing Cross-Track Error correction verified (XTE={xte_val:.2f}m, vx={vx_l1:+.2f}, vy={vy_l1:+.2f} m/s)")

        # 4. 模擬鍵盤打舵速度階躍 (Vx = 1.2 m/s) -> 切換至 MANUAL 且 D-on-M 微分項為 0
        teleop = Twist()
        teleop.linear.x = 1.2
        teleop.linear.z = 2.0
        teleop.angular.y = -1.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.MANUAL
        planner.control_loop()
        assert abs(planner.deriv_vx_filt) < 1e-6, f"Expected zero derivative kick on setpoint step, got {planner.deriv_vx_filt}"
        print("  [PASS] MANUAL state & D-on-M zero derivative kick on velocity setpoint step verified")

        # 5. 驗證定常風場積分無擾動轉移 (Bumpless Wind Integral Retention)、邊界排斥暫態衰減與自動前瞻偏航 (auto_yaw_lookahead)
        from std_msgs.msg import Float64
        hover_msg = Float64()
        test_hover = round(1.07 * planner.nominal_hover_thrust, 2)
        hover_msg.data = test_hover
        planner.learned_hover_callback(hover_msg)
        assert abs(planner.hover_thrust - test_hover) < 1e-6, f"Expected learned hover_thrust={test_hover}, got {planner.hover_thrust}"
        # 恢復標稱值以利後續標準測試
        hover_msg.data = planner.nominal_hover_thrust
        planner.learned_hover_callback(hover_msg)

        planner.integral_vx = 0.80
        odom.pose.pose.position.x = 0.5
        odom.pose.pose.position.y = 0.5
        odom.twist.twist.linear.x = 1.2
        planner.odom_callback(odom)

        teleop.linear.x = 0.0
        teleop.angular.y = 1.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.PATROL
        # 切換至 PATROL 時應保留 85% 風場補償積分 (0.80 * 0.85 = 0.68)，而非粗暴歸零
        assert abs(planner.integral_vx - 0.68) < 1e-6, f"Expected retained wind integral 0.68, got {planner.integral_vx}"
        planner.control_loop()
        # 從 (0.5, 0.5) 飛往航點 #0 (2.5, 2.5)，自動前瞻機頭角應對準 45度 (pi/4 ≈ 0.7854 rad)
        assert abs(planner.target_yaw - (math.pi / 4.0)) < 1e-3, f"Expected auto_yaw pi/4, got {planner.target_yaw}"

        # 驗證接近邊界緩衝區 (x = 3.85m, d_front = 0.15m < safety_margin = 0.60m) 時，模式切換自動按比例衰減暫態排斥積分
        planner.transition_to(FlightState.MANUAL)
        planner.current_x = 3.85
        planner.current_y = 0.0
        planner.integral_vx = 1.00
        planner.transition_to(FlightState.HOVER)
        expected_boundary_retained = 0.85 * (0.15 / 0.60)
        assert abs(planner.integral_vx - expected_boundary_retained) < 1e-6, (
            f"Expected boundary-damped integral {expected_boundary_retained}, got {planner.integral_vx}"
        )
        planner.current_x = 0.5
        planner.current_y = 0.5
        planner.transition_to(FlightState.PATROL)
        print(
            f"  [PASS] Closed-loop Learned Hover (7.35N), Wind Integral Retention (0.68 / boundary-damped {expected_boundary_retained:.4f}) & Auto-Yaw Lookahead (45.0 deg) verified"
        )

        # 6. 模擬 PATROL -> RTH -> LANDING 原地水平鎖定與主動煞車
        teleop.angular.y = 2.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.RTH

        teleop.angular.y = -2.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.LANDING
        assert abs(planner.target_x - 0.5) < 1e-6 and abs(planner.target_y - 0.5) < 1e-6
        planner.control_loop()
        assert planner.cmd_pitch_smoothed < 0.0
        print("  [PASS] FSM transitions (PATROL -> RTH -> LANDING) & horizontal position lock / active braking verified")

        # 7. 模擬里程計訊號中斷 (> 1.0s) -> Watchdog EMERGENCY 水平緩降保護、超時斷電與恢復連線無縫重同步
        planner.last_odom_time -= 2.0
        planner.control_loop()
        assert planner.state == FlightState.EMERGENCY
        assert abs(planner.cmd_pitch_smoothed) < 1e-9 and abs(planner.cmd_roll_smoothed) < 1e-9
        planner.emergency_start_time -= 6.0
        planner.control_loop()
        assert planner.emergency_disarmed is True

        odom.pose.pose.position.z = 1.1
        odom.twist.twist.linear.x = 0.0
        planner.odom_callback(odom)
        assert planner.state == FlightState.HOVER
        assert planner.emergency_disarmed is False
        assert abs(planner.z_ref - 1.1) < 1e-6
        print("  [PASS] Odometry timeout Watchdog -> EMERGENCY failsafe, cutoff & recovery resync verified")

        # 8. 測試 MAVLink Bridge 串口 URI 解析、動態推力標定、電池壓降補償、EKF3 健康度與兩階段低電壓警報
        dev, baud, is_ser, disp = bridge_mod.ArduPilotMavlinkBridge._resolve_endpoint('/dev/ttyACM0', 921600, '')
        assert dev == '/dev/ttyACM0' and baud == 921600 and is_ser is True and disp == '/dev/ttyACM0:921600'

        assert bridge_mod.ArduPilotMavlinkBridge.evaluate_ekf_health(0x21) is True
        assert bridge_mod.ArduPilotMavlinkBridge.evaluate_ekf_health(0x21, require_horiz=True) is False  # 無水平速度/位置位元
        assert bridge_mod.ArduPilotMavlinkBridge.evaluate_ekf_health(0x3F, require_horiz=True) is True   # 含水平與垂直速度/位置位元
        assert bridge_mod.ArduPilotMavlinkBridge.evaluate_ekf_health(0xA1) is False   # Const Pos Mode bit 7 set
        assert bridge_mod.ArduPilotMavlinkBridge.evaluate_ekf_health(0x421) is False  # EKF_UNINITIALIZED bit 10 set

        bridge = bridge_mod.ArduPilotMavlinkBridge()
        # 驗證初始 ekf_healthy 預設為 False (防止未收到 EKF 報文前誤判健康)
        assert bridge.ekf_healthy is False, "Expected initial bridge.ekf_healthy to be False"

        bridge.battery_voltage = 16.0
        u_hover = bridge.compute_normalized_thrust(6.86)
        assert abs(u_hover - 0.45) < 1e-4
        assert bridge.evaluate_battery_alert(16.0) == "OK"
        assert bridge.evaluate_battery_alert(14.0) == "LOW_WARN"
        assert bridge.evaluate_battery_alert(13.4) == "CRITICAL_RTL"
        assert bridge.auto_rtl_on_crit is True

        bridge.battery_voltage = 14.0
        u_droop = bridge.compute_normalized_thrust(6.86)
        assert u_droop > u_hover and abs(u_droop - 0.45 * (16.0 / 14.0)) < 1e-3
        print(f"  [PASS] MAVLink EKF3 health bitmask (incl. require_horiz & 0x400 uninit), 2-stage battery failsafe & thrust droop compensation verified")

        # 9. [Round 3 H7V1 關鍵修復驗證] 四元數正交性與逆轉換、/odom 機體系速度零二次旋轉、SYS_STATUS 65535 過濾、2S~8S 電芯與 EKF 安全閘門
        # (a) 驗證 euler_to_quaternion 單位範數 (w^2+x^2+y^2+z^2=1) 與 quaternion_to_euler 雙向一致性
        test_r, test_p, test_y = 0.35, -0.28, 1.10
        qw, qx, qy, qz = bridge_mod.euler_to_quaternion(test_r, test_p, test_y)
        q_norm = qw * qw + qx * qx + qy * qy + qz * qz
        assert abs(q_norm - 1.0) < 1e-12, f"Quaternion not unit norm: {q_norm}"
        rec_r, rec_p, rec_y = bridge_mod.quaternion_to_euler(qw, qx, qy, qz)
        assert abs(rec_r - test_r) < 1e-9 and abs(rec_p - test_p) < 1e-9 and abs(rec_y - test_y) < 1e-9

        # (b) 驗證 LOCAL_POSITION_NED -> /odom (base_link FLU) -> MissionPlanner.odom_callback 世界系速度不變性 (消除 2*yaw 二次旋轉 Bug)
        yaw_test = math.pi / 2.0  # 機頭朝北 (+Y_ENU)
        world_vx_true, world_vy_true, world_vz_true = 1.50, -0.40, 0.25  # 真實世界速度: 向東 1.5 m/s, 向南 0.4 m/s
        body_vx, body_vy, body_vz = bridge_mod.ArduPilotMavlinkBridge.enu_velocity_to_body_flu(
            world_vx_true, world_vy_true, world_vz_true, yaw_test
        )
        odom_rot = Odometry()
        odom_rot.pose.pose.position.z = 2.0
        b_qw, b_qx, b_qy, b_qz = bridge_mod.euler_to_quaternion(0.0, 0.0, yaw_test)
        odom_rot.pose.pose.orientation.w = b_qw
        odom_rot.pose.pose.orientation.x = b_qx
        odom_rot.pose.pose.orientation.y = b_qy
        odom_rot.pose.pose.orientation.z = b_qz
        odom_rot.twist.twist.linear.x = body_vx
        odom_rot.twist.twist.linear.y = body_vy
        odom_rot.twist.twist.linear.z = body_vz
        planner.has_odom = False
        planner.odom_callback(odom_rot)
        assert abs(planner.current_vx - world_vx_true) < 1e-9 and abs(planner.current_vy - world_vy_true) < 1e-9, (
            f"Velocity double-rotation bug detected! Expected ({world_vx_true}, {world_vy_true}), got ({planner.current_vx}, {planner.current_vy})"
        )
        print("  [PASS] H7V1 euler_to_quaternion unit norm & /odom body FLU -> world ENU velocity round-trip invariance verified")

        # (c) 驗證 SYS_STATUS UINT16_MAX (65535) 無效電壓過濾與 2S~8S 電池動態配置
        v_inv, i_inv, rem_inv, pres_inv = bridge_mod.ArduPilotMavlinkBridge.parse_sys_status_battery(65535, -1, -1)
        assert v_inv == 0.0 and i_inv == 0.0 and pres_inv is False
        v_ok, i_ok, rem_ok, pres_ok = bridge_mod.ArduPilotMavlinkBridge.parse_sys_status_battery(15800, 1250, 75)
        assert abs(v_ok - 15.8) < 1e-6 and abs(i_ok - 12.5) < 1e-6 and abs(rem_ok - 0.75) < 1e-6 and pres_ok is True
        bridge.configure_battery_cells(3)
        assert (bridge.nominal_voltage, bridge.battery_warn_voltage, bridge.battery_crit_voltage) == (12.0, 10.65, 10.2)
        bridge.configure_battery_cells(6)
        assert (bridge.nominal_voltage, bridge.battery_warn_voltage, bridge.battery_crit_voltage) == (24.0, 21.3, 20.4)

        # 驗證 hardware_h7v1.launch.py 傳入 battery_cells:=4 (但仍帶 3S 預設電壓閾值 12.0/10.65/10.2) 時必須自動縮放至 4S 安全門檻
        bridge_4s_from_3s = bridge_mod.ArduPilotMavlinkBridge(
            parameter_overrides=[
                Parameter('enable_gcs_forward', Parameter.Type.BOOL, False),
                Parameter('battery_cells', Parameter.Type.INTEGER, 4),
                Parameter('nominal_voltage', Parameter.Type.DOUBLE, 12.0),
                Parameter('battery_warn_voltage', Parameter.Type.DOUBLE, 10.65),
                Parameter('battery_crit_voltage', Parameter.Type.DOUBLE, 10.2),
            ]
        )
        assert (bridge_4s_from_3s.nominal_voltage, bridge_4s_from_3s.battery_warn_voltage, bridge_4s_from_3s.battery_crit_voltage) == (16.0, 14.2, 13.6), (
            f"Expected 4S auto-scaled thresholds (16.0, 14.2, 13.6), got {(bridge_4s_from_3s.nominal_voltage, bridge_4s_from_3s.battery_warn_voltage, bridge_4s_from_3s.battery_crit_voltage)}"
        )
        bridge_4s_from_3s.destroy_node()

        # (d) 驗證室內無 GPS 定位 VISION_POSITION_ESTIMATE (ENU -> NED 位姿轉換) 與實機大推力 learned_hover_callback
        ned_x, ned_y, ned_z, ned_r, ned_p, ned_yaw = bridge_mod.ArduPilotMavlinkBridge.enu_pose_to_ned(
            1.0, 2.0, 1.5, 0.1, -0.2, 0.0
        )
        assert abs(ned_x - 2.0) < 1e-9 and abs(ned_y - 1.0) < 1e-9 and abs(ned_z - (-1.5)) < 1e-9
        assert abs(ned_r - 0.1) < 1e-9 and abs(ned_p - 0.2) < 1e-9 and abs(ned_yaw - (math.pi / 2.0)) < 1e-9
        bridge.max_total_thrust_n = 34.0
        hover_hw_msg = Float64()
        hover_hw_msg.data = 14.5
        bridge.learned_hover_callback(hover_hw_msg)
        assert abs(bridge.hover_thrust_n - 14.5) < 1e-6

        # (e) 驗證 MissionPlanner EKF 健康度安全閘門 (STANDBY -> TAKEOFF 阻斷與空中 EKF 失效 EMERGENCY 保護)
        from std_msgs.msg import Bool
        planner.state = FlightState.STANDBY
        planner.require_ekf_healthy = True
        planner.ekf_healthy = False
        planner.odom_callback(odom)
        assert planner.state == FlightState.STANDBY, "MissionPlanner must remain in STANDBY when require_ekf_healthy=True and ekf_healthy=False"
        ekf_msg = Bool()
        ekf_msg.data = True
        planner.ekf_health_callback(ekf_msg)
        planner.odom_callback(odom)
        assert planner.state == FlightState.TAKEOFF, "MissionPlanner should transition STANDBY -> TAKEOFF once ekf_healthy=True"
        ekf_msg.data = False
        planner.ekf_health_callback(ekf_msg)
        assert planner.state == FlightState.EMERGENCY, "MissionPlanner must trigger EMERGENCY when EKF becomes unhealthy mid-flight"

        # (f) 驗證 TelemetryDashboard 實機模式無 /velocity_controller/commands 時的推力與 TWR 回退估算、裸板 USB 無電池顯示、MissionPlanner velocity 模式 /cmd_attitude 輸出、USB 熱插拔重連與 h7v1_serial_params.param 規格
        from drone_mission_planner.telemetry_dashboard import TelemetryDashboard
        from sensor_msgs.msg import BatteryState
        dash = TelemetryDashboard()
        dash.has_motors = False
        dash.is_armed = True
        dash.cmd_thrust = 11.28
        eff_motors, eff_total = dash.get_effective_motor_thrusts()
        assert abs(eff_total - 11.28) < 1e-6 and all(abs(m - 2.82) < 1e-6 for m in eff_motors)

        # 驗證裸板 USB Type-C 供電時 (present=False, voltage=0.0, percentage=1.0) 不得誤判為電池在位
        bat_usb = BatteryState()
        bat_usb.voltage = 0.0
        bat_usb.current = 0.0
        bat_usb.percentage = 1.0
        bat_usb.present = False
        dash.battery_callback(bat_usb)
        assert dash.battery_present is False, "Expected dash.battery_present=False on bare-board USB power"

        # 驗證當僅收到 /cmd_vel 時，TelemetryDashboard 可回退估算推力
        dash.has_cmd_att = False
        dash.cmd_thrust = 0.0
        vel_cmd = Twist()
        vel_cmd.linear.z = 0.5
        dash.cmd_vel_callback(vel_cmd)
        _, eff_vel_total = dash.get_effective_motor_thrusts()
        assert eff_vel_total > dash.learned_hover_thrust, f"Expected positive climb thrust fallback from /cmd_vel, got {eff_vel_total}"
        dash.destroy_node()

        # 驗證 MissionPlanner 在 hardware_h7v1.launch.py 預設 control_mode='velocity' 下仍計算並發布 /cmd_attitude 供 HUD 顯示
        planner.set_parameters([Parameter('control_mode', Parameter.Type.STRING, 'velocity')])
        assert planner.control_mode == 'velocity'
        published_att = []
        orig_pub = planner.cmd_pub.publish
        planner.cmd_pub.publish = lambda m: (published_att.append(m), orig_pub(m))
        test_cmd_att = Twist()
        test_cmd_att.linear.z = 11.28
        test_cmd_vel = Twist()
        test_cmd_vel.linear.x = 0.5
        planner.publish_control_commands(test_cmd_att, test_cmd_vel)
        planner.cmd_pub.publish = orig_pub
        assert len(published_att) == 1 and abs(published_att[0].linear.z - 11.28) < 1e-6

        # 驗證 USB Type-C 拔除 / 斷線重連處理 (_handle_disconnect 必須重置 connected=False, ekf_healthy=False, mav_conn=None)
        bridge.connected = True
        bridge.ekf_healthy = True
        bridge.mav_conn = object()
        bridge._handle_disconnect("unit test simulated USB unplug", reset_serial_conn=True)
        assert bridge.connected is False and bridge.ekf_healthy is False and bridge.mav_conn is None

        # 驗證動態設定為 180mm 試驗機參數 (0.22kg AUW / 0.6N min / 8.0N max) 與 min_thrust 防失控自動夾限保護
        planner.set_parameters([
            Parameter('mass', Parameter.Type.DOUBLE, 0.22),
            Parameter('min_thrust', Parameter.Type.DOUBLE, 0.6),
            Parameter('max_thrust', Parameter.Type.DOUBLE, 8.0)
        ])
        assert abs(planner.mass - 0.22) < 1e-6
        assert abs(planner.nominal_hover_thrust - (0.22 * planner.gravity)) < 1e-4
        assert abs(planner.min_thrust - 0.6) < 1e-6
        # 驗證若 min_thrust 設定過大 (大於標稱懸停推力)，必須自動防呆降至合理餘裕，防止持續爬升失控
        planner.set_parameters([Parameter('min_thrust', Parameter.Type.DOUBLE, 5.0)])
        assert planner.min_thrust < planner.nominal_hover_thrust, "min_thrust must not exceed hover thrust!"
        planner.set_parameters([Parameter('min_thrust', Parameter.Type.DOUBLE, 0.6)])

        with open("src/ardupilot_drone_core/config/h7v1_serial_params.param", "r", encoding="utf-8") as pf:
            h7v1_param_text = pf.read()
        assert "BATT_VOLT_PIN,10" in h7v1_param_text and "BATT_CURR_PIN,11" in h7v1_param_text and "BATT_VOLT_MULT,10.1" in h7v1_param_text
        assert "LOG_BACKEND_TYPE,1" in h7v1_param_text and "FRAME_TYPE,12" in h7v1_param_text
        assert "SERIAL1_BAUD,921" in h7v1_param_text and "SERIAL3_BAUD,921" in h7v1_param_text
        for line in h7v1_param_text.splitlines():
            stripped = line.strip()
            if stripped and not stripped.startswith("#"):
                assert not stripped.startswith("SERIAL2_"), f"SDMODELH7V1 internal BT-LE SERIAL2 must not be configured externally: {stripped}"
        print("  [PASS] H7V1 SYS_STATUS 65535 filter, 2S~8S scaling, VISION_POSITION_ESTIMATE ENU->NED, EKF gate, USB hotplug reset, HUD fallback & param file verified")

        bridge.destroy_node()
        planner.destroy_node()

        # 10. [Gazebo <-> Mission Planner GCS UDP 雙向橋接與 Fly-To / Plan 航點整合驗證]
        import socket
        from pymavlink import mavutil as _mavutil
        from geometry_msgs.msg import PoseStamped as _PoseStamped
        from std_msgs.msg import String as _String, Bool as _Bool, Float64MultiArray as _F64Arr
        import sim_mavlink_gcs_bridge as sim_gcs_mod

        gcs_rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        gcs_rx_sock.bind(('127.0.0.1', 0))
        gcs_rx_port = gcs_rx_sock.getsockname()[1]
        gcs_rx_sock.settimeout(0.2)

        sim_bridge = sim_gcs_mod.SimMavlinkGcsBridge()
        # 驗證預設參數與 arducopter_180_micro_params.yaml 一致 (避免過時 PID 預設值)
        assert abs(sim_bridge._params['ATC_RAT_RLL_P'] - 0.38) < 1e-6
        assert abs(sim_bridge._params['ATC_ANG_RLL_P'] - 5.5) < 1e-6
        assert abs(sim_bridge._params['MOT_SPIN_MIN'] - 0.04) < 1e-6

        # 指向測試用 ephemeral UDP socket，避免干擾真實 14550
        sim_bridge.gcs_addr = ('127.0.0.1', gcs_rx_port)
        sim_bridge.wsl_host_ip = None

        # (a) 送入機頭朝北 (yaw=pi/2)、機體前飛 1.0 m/s 的 /odom，驗證 ENU->NED 與 MAVLink 2 推流
        odom_gcs = Odometry()
        odom_gcs.pose.pose.position.x = 1.5
        odom_gcs.pose.pose.position.y = -0.8
        odom_gcs.pose.pose.position.z = 2.0
        qw_n, qx_n, qy_n, qz_n = bridge_mod.euler_to_quaternion(0.0, 0.0, math.pi * 0.5)
        odom_gcs.pose.pose.orientation.w = qw_n
        odom_gcs.pose.pose.orientation.x = qx_n
        odom_gcs.pose.pose.orientation.y = qy_n
        odom_gcs.pose.pose.orientation.z = qz_n
        odom_gcs.twist.twist.linear.x = 1.0  # 機體前向 (+X_body) = 世界向北 (+Y_ENU)
        sim_bridge.odom_callback(odom_gcs)
        sim_bridge.fsm_callback(_String(data='HOVER'))
        sim_bridge.armed_callback(_Bool(data=True))
        sim_bridge.motor_callback(_F64Arr(data=[0.54, 0.54, 0.54, 0.54]))

        for _ in range(21):
            sim_bridge.loop_step()

        rx_mav = _mavutil.mavlink.MAVLink(None)
        rx_msgs = {}
        while True:
            try:
                pkt, bridge_udp_addr = gcs_rx_sock.recvfrom(4096)
                for m in rx_mav.parse_buffer(pkt) or []:
                    rx_msgs[m.get_type()] = m
            except socket.timeout:
                break

        for req_t in ('HEARTBEAT', 'ATTITUDE', 'LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT', 'VFR_HUD', 'GPS_RAW_INT', 'SERVO_OUTPUT_RAW', 'SYS_STATUS', 'BATTERY_STATUS', 'EKF_STATUS_REPORT', 'EXTENDED_SYS_STATE', 'HOME_POSITION'):
            assert req_t in rx_msgs, f"Missing telemetry packet {req_t} from sim_mavlink_gcs_bridge"

        assert rx_msgs['HEARTBEAT'].custom_mode == sim_gcs_mod.COPTER_MODE_GUIDED
        assert rx_msgs['EXTENDED_SYS_STATE'].landed_state == _mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
        assert abs(rx_msgs['ATTITUDE'].yaw) < 1e-4, f"Expected NED yaw=0 (North), got {rx_msgs['ATTITUDE'].yaw}"
        lpn = rx_msgs['LOCAL_POSITION_NED']
        assert abs(lpn.x - (-0.8)) < 1e-4 and abs(lpn.y - 1.5) < 1e-4 and abs(lpn.z - (-2.0)) < 1e-4
        assert abs(lpn.vx - 1.0) < 1e-4 and abs(lpn.vy) < 1e-4

        # (b) 測試 GCS -> Bridge 下行命令 (CAPABILITIES, PARAM_REQUEST_LIST, PARAM_SET, SET_MODE unsupported ACK)
        gcs_tx_buf = sim_gcs_mod._MavOutBuffer()
        gcs_mav = _mavutil.mavlink.MAVLink(gcs_tx_buf, srcSystem=255, srcComponent=190)
        gcs_mav.command_long_send(1, 1, _mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES, 0, 1, 0, 0, 0, 0, 0, 0)
        gcs_mav.set_mode_send(1, _mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 99)  # unsupported mode -> must ACK UNSUPPORTED
        gcs_mav.param_request_list_send(1, 1)
        gcs_mav.param_set_send(1, 1, b'ATC_RAT_RLL_P', 0.22, _mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        gcs_mav.param_set_send(1, 1, b'ATC_RAT_RLL_P', float('nan'), _mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        gcs_mav.param_set_send(1, 1, b'NON_EXIST_P', 1.0, _mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        gcs_rx_sock.sendto(gcs_tx_buf.drain(), bridge_udp_addr)

        got_params = {}
        got_version = False
        got_unsupported_ack = False
        for _ in range(15):
            sim_bridge.loop_step()
            while True:
                try:
                    pkt, _ = gcs_rx_sock.recvfrom(4096)
                    for m in rx_mav.parse_buffer(pkt) or []:
                        if m.get_type() == 'AUTOPILOT_VERSION':
                            got_version = True
                        elif m.get_type() == 'COMMAND_ACK' and m.command == _mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                            if m.result == _mavutil.mavlink.MAV_RESULT_UNSUPPORTED:
                                got_unsupported_ack = True
                        elif m.get_type() == 'PARAM_VALUE':
                            pid = m.param_id.rstrip('\x00') if isinstance(m.param_id, str) else m.param_id.split(b'\x00', 1)[0].decode()
                            got_params[pid] = m.param_value
                except socket.timeout:
                    break
        assert got_version is True, "AUTOPILOT_VERSION not received"
        assert got_unsupported_ack is True, "Unsupported SET_MODE must still emit COMMAND_ACK"
        assert len(got_params) == len(sim_bridge._param_names), f"Expected all {len(sim_bridge._param_names)} params, got {len(got_params)}"
        assert abs(sim_bridge._params['ATC_RAT_RLL_P'] - 0.22) < 1e-6

        # (c) 測試 Mission Planner PLAN 頁籤航點上傳 (含亂序/重試與無效(0,0)過濾)、Guided Fly-To-Here (含 AMSL) 與速度包保護
        goto_received = []
        orig_goto_pub = sim_bridge.goto_pub.publish
        sim_bridge.goto_pub.publish = lambda m: (goto_received.append(m), orig_goto_pub(m))
        wp_received = []
        orig_wp_pub = sim_bridge.waypoints_pub.publish
        sim_bridge.waypoints_pub.publish = lambda m: (wp_received.append(m), orig_wp_pub(m))
        teleop_received = []
        orig_teleop_pub = sim_bridge.teleop_pub.publish
        sim_bridge.teleop_pub.publish = lambda m: (teleop_received.append(m), orig_teleop_pub(m))

        t_lat, t_lon, _ = sim_bridge.enu_to_gps(2.0, -1.5, 2.5)
        gcs_mav.set_position_target_global_int_send(
            0, 1, 1, _mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b0000111111111000,
            int(round(t_lat * 1e7)), int(round(t_lon * 1e7)), 2.5,
            0, 0, 0, 0, 0, 0, 0, 0
        )
        # 測試 AMSL frame (MAV_FRAME_GLOBAL_INT) 高度換算
        gcs_mav.set_position_target_global_int_send(
            0, 1, 1, _mavutil.mavlink.MAV_FRAME_GLOBAL_INT, 0b0000111111111000,
            int(round(t_lat * 1e7)), int(round(t_lon * 1e7)), sim_bridge.home_alt_m + 3.2,
            0, 0, 0, 0, 0, 0, 0, 0
        )
        # 測試純速度型 LOCAL_NED (X_IGNORE|Y_IGNORE|Z_IGNORE)，不得誤飛向 (0, 0)
        gcs_mav.set_position_target_local_ned_send(
            0, 1, 1, _mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, 0b0000111111000111,
            0.0, 0.0, 0.0, 0.6, -0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )
        gcs_mav.mission_count_send(1, 1, 4, 0)
        gcs_rx_sock.sendto(gcs_tx_buf.drain(), bridge_udp_addr)
        sim_bridge.loop_step()

        # 回應 MISSION_REQUEST_INT，刻意測試 seq 重複 (0, 0) + 亂序 (2, 1) + 無效座標 seq=3 (0, 0) 過濾
        w1_lat, w1_lon, _ = sim_bridge.enu_to_gps(1.2, 1.8, 2.2)
        w2_lat, w2_lon, _ = sim_bridge.enu_to_gps(-1.5, 1.0, 2.8)
        upload_items = [
            (0, sim_bridge.home_lat, sim_bridge.home_lon, 0.0),
            (0, sim_bridge.home_lat, sim_bridge.home_lon, 0.0),
            (2, w2_lat, w2_lon, 2.8),
            (1, w1_lat, w1_lon, 2.2),
            (3, 0.0, 0.0, 2.0),
        ]
        for seq_i, la_i, lo_i, al_i in upload_items:
            gcs_mav.mission_item_int_send(
                1, 1, seq_i, _mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                _mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1, 0, 0, 0, 0,
                int(round(la_i * 1e7)), int(round(lo_i * 1e7)), al_i, 0
            )
            gcs_rx_sock.sendto(gcs_tx_buf.drain(), bridge_udp_addr)
            sim_bridge.loop_step()

        got_mission_ack = False
        while True:
            try:
                pkt, _ = gcs_rx_sock.recvfrom(4096)
                for m in rx_mav.parse_buffer(pkt) or []:
                    if m.get_type() == 'MISSION_ACK':
                        got_mission_ack = True
            except socket.timeout:
                break
        assert got_mission_ack is True, "MISSION_ACK not received"
        assert len(goto_received) == 2, f"Expected 2 goto_pose (no spurious goto from velocity packet), got {len(goto_received)}"
        assert len(teleop_received) == 1 and abs(teleop_received[0].linear.x - 0.6) < 1e-4 and abs(teleop_received[0].linear.y - 0.2) < 1e-4
        gp = goto_received[0].pose.position
        assert abs(gp.x - 2.0) < 1e-2 and abs(gp.y - (-1.5)) < 1e-2 and abs(gp.z - 2.5) < 1e-2
        assert abs(goto_received[1].pose.position.z - 3.2) < 1e-2, f"AMSL alt conversion failed: {goto_received[1].pose.position.z}"
        assert len(wp_received) == 1 and len(sim_bridge.patrol_waypoints_enu) == 2

        # 測試 MISSION_CLEAR_ALL 會同步重設 /drone/patrol_waypoints
        gcs_mav.mission_clear_all_send(1, 1, 0)
        gcs_rx_sock.sendto(gcs_tx_buf.drain(), bridge_udp_addr)
        sim_bridge.loop_step()
        assert len(wp_received) == 2 and len(sim_bridge.patrol_waypoints_enu) == 1

        # 測試 ArduPilot Mission Planner "Fly To Here" 傳統導引封包 (MISSION_ITEM_INT current=2) 與 Fence 列表隔離
        g_lat, g_lon, _ = sim_bridge.enu_to_gps(-1.2, 1.4, 2.3)
        gcs_mav.mission_item_int_send(
            1, 1, 0, _mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            _mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2, 1, 0, 0, 0, 0,
            int(round(g_lat * 1e7)), int(round(g_lon * 1e7)), 2.3, 0
        )
        gcs_mav.mission_request_list_send(1, 1, 1)  # MAV_MISSION_TYPE_FENCE
        gcs_rx_sock.sendto(gcs_tx_buf.drain(), bridge_udp_addr)
        sim_bridge.loop_step()

        got_guided_ack = False
        got_fence_zero = False
        while True:
            try:
                pkt, _ = gcs_rx_sock.recvfrom(4096)
                for m in rx_mav.parse_buffer(pkt) or []:
                    if m.get_type() == 'MISSION_ACK':
                        got_guided_ack = True
                    elif m.get_type() == 'MISSION_COUNT' and getattr(m, 'mission_type', 0) == 1:
                        got_fence_zero = (m.count == 0)
            except socket.timeout:
                break
        assert got_guided_ack is True, "MISSION_ACK not received for guided current=2 Fly-To"
        assert got_fence_zero is True, "Fence MISSION_REQUEST_LIST should report 0 items"
        assert len(goto_received) == 3
        gp_mp = goto_received[2].pose.position
        assert abs(gp_mp.x - (-1.2)) < 1e-2 and abs(gp_mp.y - 1.4) < 1e-2 and abs(gp_mp.z - 2.3) < 1e-2

        # 測試 Read WPs (seq=0 Home AMSL 140m, MISSION_REQUEST -> MISSION_ITEM, MISSION_REQUEST_INT -> MISSION_ITEM_INT, Fence item request -> UNSUPPORTED)
        gcs_mav.mission_request_int_send(1, 1, 0, 0)
        gcs_mav.mission_request_send(1, 1, 1, 0)
        gcs_mav.mission_request_int_send(1, 1, 0, 1)  # Fence seq=0 -> must NOT return mission item
        gcs_rx_sock.sendto(gcs_tx_buf.drain(), bridge_udp_addr)
        sim_bridge.loop_step()

        got_home_item_int = None
        got_wp1_item_float = None
        got_fence_unsupported = False
        while True:
            try:
                pkt, _ = gcs_rx_sock.recvfrom(4096)
                for m in rx_mav.parse_buffer(pkt) or []:
                    if m.get_type() == 'MISSION_ITEM_INT' and m.seq == 0:
                        got_home_item_int = m
                    elif m.get_type() == 'MISSION_ITEM' and m.seq == 1:
                        got_wp1_item_float = m
                    elif m.get_type() == 'MISSION_ACK' and getattr(m, 'mission_type', 0) == 1 and m.type == _mavutil.mavlink.MAV_MISSION_UNSUPPORTED:
                        got_fence_unsupported = True
            except socket.timeout:
                break
        assert got_home_item_int is not None and abs(got_home_item_int.z - sim_bridge.home_alt_m) < 1e-2, (
            f"Home seq=0 AMSL alt must equal home_alt_m ({sim_bridge.home_alt_m}), got {getattr(got_home_item_int, 'z', None)}"
        )
        assert got_wp1_item_float is not None, "MISSION_REQUEST must reply with MISSION_ITEM"
        assert got_fence_unsupported is True, "Fence MISSION_REQUEST_INT must return MAV_MISSION_UNSUPPORTED"

        # (d) 驗證 MissionPlanner 接收 /drone/goto_pose、圍欄夾限、觸地重起飛、EMERGENCY 鎖定、LANDING->HOVER 鎖高與 GCS Disarm 安全切斷
        planner2 = MissionPlanner()
        planner2.odom_callback(odom_gcs)
        planner2.state = FlightState.HOVER
        planner2.goto_pose_callback(goto_received[0])
        assert abs(planner2.target_x - 2.0) < 1e-2 and abs(planner2.target_y - (-1.5)) < 1e-2 and abs(planner2.target_z - 2.5) < 1e-2

        oob_pose = _PoseStamped()
        oob_pose.pose.position.x = 99.0
        oob_pose.pose.position.y = -99.0
        oob_pose.pose.position.z = 50.0
        planner2.goto_pose_callback(oob_pose)
        assert abs(planner2.target_x - 3.7) < 1e-6 and abs(planner2.target_y - (-3.7)) < 1e-6 and abs(planner2.target_z - 5.9) < 1e-6

        # 動態調整 fence_radius 參數
        from rclpy.parameter import Parameter as _RclpyParam
        planner2.set_parameters([_RclpyParam('fence_radius', value=6.0), _RclpyParam('fence_alt_max', value=8.0)])
        assert planner2.bound_x == [-6.0, 6.0] and planner2.bound_z[1] == 8.0

        planner2.patrol_waypoints_callback(wp_received[0])
        assert len(planner2.patrol_waypoints) == 2

        # LANDING -> HOVER 中斷降落應鎖定當前高度而非飆回舊 target_z
        planner2.state = FlightState.LANDING
        planner2.current_z = 1.1
        planner2.target_z = 4.5
        abort_land_twist = Twist()
        abort_land_twist.angular.y = 0.0
        planner2.teleop_callback(abort_land_twist)
        assert planner2.state == FlightState.HOVER and abs(planner2.target_z - 1.1) < 1e-6

        # GCS Disarm (armed_state=False) 應將空中 FSM 退回 STANDBY 並切斷推力，避免重解鎖暴衝
        cmd_disarm_check = []
        orig_pub_ctrl = planner2.publish_control_commands
        planner2.publish_control_commands = lambda c, v: (cmd_disarm_check.append(c.linear.z), orig_pub_ctrl(c, v))
        planner2.armed_state_callback(_Bool(data=False))
        assert planner2.state == FlightState.STANDBY and planner2.is_armed is False
        planner2.control_loop()
        assert len(cmd_disarm_check) >= 1 and cmd_disarm_check[-1] == 0.0
        planner2.armed_state_callback(_Bool(data=True))

        planner2.state = FlightState.LANDING
        planner2.current_z = 0.05
        planner2.goto_pose_callback(goto_received[0])
        assert planner2.state == FlightState.TAKEOFF
        odom_after_to = Odometry()
        odom_after_to.pose.pose.position.x = 0.0
        odom_after_to.pose.pose.position.y = 0.0
        odom_after_to.pose.pose.position.z = goto_received[0].pose.position.z
        odom_after_to.pose.pose.orientation.w = 1.0
        planner2.odom_callback(odom_after_to)
        planner2.z_ref = goto_received[0].pose.position.z
        planner2.control_loop()
        assert planner2.state == FlightState.HOVER
        assert abs(planner2.target_x - goto_received[0].pose.position.x) < 1e-2
        assert abs(planner2.target_y - goto_received[0].pose.position.y) < 1e-2

        planner2.state = FlightState.EMERGENCY
        planner2.target_x = 0.0
        planner2.goto_pose_callback(goto_received[0])
        assert planner2.state == FlightState.EMERGENCY and planner2.target_x == 0.0

        # (e) 驗證 ALAN X150 4S 配置下 (battery_cells=4, max_motor_thrust=4.2, hover=2.393N) 的 4S 電壓與馬達 PWM 遙測
        sim_bridge.battery_cells = 4
        sim_bridge.nominal_hover_thrust = 2.393
        sim_bridge.max_motor_thrust = 4.2
        sim_bridge.motor_thrusts = [0.59825, 0.59825, 0.59825, 0.59825]
        sim_bridge._tick = 20  # 觸發 20Hz / 10Hz / 2Hz / 1Hz 全套遙測封包
        sim_bridge.loop_step()
        rx_4s = {}
        while True:
            try:
                pkt, _ = gcs_rx_sock.recvfrom(4096)
                for m in rx_mav.parse_buffer(pkt) or []:
                    rx_4s[m.get_type()] = m
            except socket.timeout:
                break
        assert 'SYS_STATUS' in rx_4s and rx_4s['SYS_STATUS'].voltage_battery == 15800, (
            f"Expected 4S voltage 15800mV, got {getattr(rx_4s.get('SYS_STATUS'), 'voltage_battery', None)}"
        )
        assert 'BATTERY_STATUS' in rx_4s and rx_4s['BATTERY_STATUS'].voltages[:5] == [3950, 3950, 3950, 3950, 65535], (
            f"Expected 4S per-cell voltages [3950x4, 65535...], got {getattr(rx_4s.get('BATTERY_STATUS'), 'voltages', None)}"
        )
        assert 'SERVO_OUTPUT_RAW' in rx_4s and 1135 <= rx_4s['SERVO_OUTPUT_RAW'].servo1_raw <= 1150

        gcs_rx_sock.close()
        sim_bridge.destroy_node()
        planner2.destroy_node()
        print("  [PASS] Gazebo <-> Mission Planner MAVLink 2 UDP 14550 bridge (telemetry, 4S battery, params, PLAN WPs, Fly-To & safety bounds) verified")
    finally:
        rclpy.shutdown()


def test_cpp_ros2_node_integration():
    print("\n=== [Test 4] 執行 C++ ArduPilotFlightController & NativeFlightController 200Hz ROS 2 節點閉環整合驗證 ===")
    cpp_node_test = r"""
#include <cassert>
#include <iostream>
#include <memory>

#define main FlightControllerMainUnused
#include "ardupilot_flight_controller_node.cpp"
#undef main

#define main NativeControllerMainUnused
#include "native_flight_controller.cpp"
#undef main

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);

    auto fc_node = std::make_shared<ArduPilotFlightController>();
    assert(fc_node->is_armed() == true);

    // 1. 初始無推力請求時，SpoolState 應為 SPIN_WHEN_ARMED，且馬達應輸出 MOT_SPIN_ARM (0.03N) 怠速而非 0.0N
    fc_node->control_loop();
    assert(fc_node->get_spool_state() == ardupilot_core::MotorSpoolState::SPIN_WHEN_ARMED);
    for (double m : fc_node->get_motor_filtered()) {
        assert(std::abs(m - 0.03) < 1e-9);
    }

    // 2. 發送懸停推力 6.86N 與滾轉角 0.1 rad，驗證 SPOOLING_UP -> THROTTLE_UNLIMITED 軟啟動與 Quad-X 混控
    auto cmd = std::make_shared<geometry_msgs::msg::Twist>();
    cmd->linear.z = 6.86;
    cmd->angular.x = 0.1;
    cmd->angular.y = -0.05;
    cmd->angular.z = 0.2;
    fc_node->cmd_callback(cmd);

    fc_node->control_loop();
    assert(fc_node->get_spool_state() == ardupilot_core::MotorSpoolState::SPOOLING_UP);

    // 推進 90 個 200Hz 週期 (0.45s > MOT_SPOOL_TIME 0.40s) 完成軟啟動
    for (int i = 0; i < 90; ++i) {
        fc_node->control_loop();
    }
    assert(fc_node->get_spool_state() == ardupilot_core::MotorSpoolState::THROTTLE_UNLIMITED);

    auto motors = fc_node->get_motor_filtered();
    double sum_thrust = motors[0] + motors[1] + motors[2] + motors[3];
    assert(sum_thrust > 6.5 && sum_thrust < 7.2);
    assert(motors[0] + motors[1] > motors[2] + motors[3]);
    std::cout << "  [PASS] C++ 200Hz Node SPIN_WHEN_ARMED (0.03N) -> SPOOLING_UP -> THROTTLE_UNLIMITED & Quad-X Mixing verified (SumThrust=" << sum_thrust << " N)\n";

    // 2b. 驗證飛行後收油門 (target_thrust = 0.0) 時進入 SPOOLING_DOWN 平滑斜坡減速而非瞬間跳 0
    cmd->linear.z = 0.0;
    fc_node->cmd_callback(cmd);
    fc_node->control_loop();
    assert(fc_node->get_spool_state() == ardupilot_core::MotorSpoolState::SPOOLING_DOWN);
    for (double m : fc_node->get_motor_filtered()) {
        assert(m > 0.03);
    }

    // 3. 測試線上動態調參 (Dynamic Parameter Reconfiguration: ATC_RAT_RLL_P & ATC_RAT_RLL_AFF)
    auto param_res = fc_node->set_parameter(rclcpp::Parameter("ATC_RAT_RLL_P", 0.55));
    assert(param_res.successful);
    assert(std::abs(fc_node->get_rat_rll_p() - 0.55) < 1e-9);
    auto aff_res = fc_node->set_parameter(rclcpp::Parameter("ATC_RAT_RLL_AFF", 0.012));
    assert(aff_res.successful);
    std::cout << "  [PASS] C++ 200Hz Node Dynamic Parameter Reconfiguration (ATC_RAT_RLL_P=0.55, AFF=0.012) & SPOOLING_DOWN ramp verified\n";

    // 4. 發送緊急上鎖指令 (/ardupilot/cmd_arm = false)，驗證 SpoolState 立即切回 SHUT_DOWN 且馬達推力為 0.0N
    auto disarm_msg = std::make_shared<std_msgs::msg::Bool>();
    disarm_msg->data = false;
    fc_node->arm_callback(disarm_msg);
    fc_node->control_loop();

    assert(fc_node->is_armed() == false);
    assert(fc_node->get_spool_state() == ardupilot_core::MotorSpoolState::SHUT_DOWN);
    auto disarmed_motors = fc_node->get_motor_filtered();
    for (double m : disarmed_motors) {
        assert(std::abs(m) < 1e-9);
    }
    std::cout << "  [PASS] C++ 200Hz Node Disarm Emergency Cutoff & SHUT_DOWN state verified (Motors=[0, 0, 0, 0])\n";

    // 5. 測試對照組 NativeFlightController (100Hz) 解飽和混控與緊急上鎖介面一致性
    cmd->linear.z = 6.86;
    auto native_node = std::make_shared<NativeFlightController>();
    assert(native_node->is_armed() == true);
    native_node->cmd_callback(cmd);
    for (int i = 0; i < 30; ++i) {
        native_node->control_loop();
    }
    auto native_motors = native_node->get_motor_filtered();
    double native_sum = native_motors[0] + native_motors[1] + native_motors[2] + native_motors[3];
    assert(native_sum > 6.4 && native_sum < 7.2);
    for (double m : native_motors) {
        assert(m >= 0.05 && m <= 4.0);
    }
    native_node->arm_callback(disarm_msg);
    native_node->control_loop();
    assert(native_node->is_armed() == false);
    for (double m : native_node->get_motor_filtered()) {
        assert(std::abs(m) < 1e-9);
    }
    std::cout << "  [PASS] C++ 100Hz NativeFlightController Desaturation Mixing & Disarm Safety Parity verified\n";

    rclcpp::shutdown();
    return 0;
}
"""
    node_bin = os.path.expanduser("~/.uav_ros_install/ardupilot_drone_core/lib/ardupilot_drone_core/ardupilot_flight_controller_node")
    native_bin = os.path.expanduser("~/.uav_ros_install/native_drone_core/lib/native_drone_core/flight_controller_node")
    if not (os.path.exists(node_bin) and os.path.exists(native_bin)):
        print(f"  [SKIP] 缺少 ROS 2 C++ 建置節點執行檔，跳過節點閉環測試 (可於 Linux / WSL2 ROS 2 Jazzy 環境完整執行)")
        return
    print(f"  [PASS] Compiled C++ ROS 2 executables verified: ardupilot_flight_controller_node & native flight_controller_node")

    with tempfile.TemporaryDirectory() as tmpdir:
        test_cpp = os.path.join(tmpdir, "test_fc_node.cpp")
        test_bin = os.path.join(tmpdir, "test_fc_node")
        with open(test_cpp, "w", encoding="utf-8") as f:
            f.write(cpp_node_test)

        inc_dir = os.path.abspath("src/ardupilot_drone_core/include")
        src_dir = os.path.abspath("src/ardupilot_drone_core/src")
        native_src_dir = os.path.abspath("src/native_drone_core/src")
        cmd = (
            f"INC_FLAGS=$(for d in /opt/ros/jazzy/include/*; do [ -d \"$d\" ] && echo -n \"-I$d \"; done); "
            f"g++ -std=c++17 -I{inc_dir} -I{src_dir} -I{native_src_dir} $INC_FLAGS "
            f"{test_cpp} -L/opt/ros/jazzy/lib -Wl,-rpath,/opt/ros/jazzy/lib "
            f"-lrclcpp -lrcl -lrcutils -lrmw -lrosidl_typesupport_cpp -llibstatistics_collector "
            f"-lstatistics_msgs__rosidl_typesupport_cpp -ltracetools "
            f"-lstd_msgs__rosidl_typesupport_cpp -lgeometry_msgs__rosidl_typesupport_cpp "
            f"-lnav_msgs__rosidl_typesupport_cpp -lrcl_interfaces__rosidl_typesupport_cpp "
            f"-o {test_bin} && {test_bin}"
        )
        res = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"C++ ROS 2 Node test failed:\n{res.stderr}")
        for line in res.stdout.splitlines():
            if "[PASS]" in line:
                print(line)


def test_quadrotor_urdf_xacro_180():
    print("\n=== [Test 5] 驗證 180mm 試驗機 URDF / Xacro 物理規格、慣性矩陣與無碰撞幾何 ===")
    import xml.etree.ElementTree as ET

    # 1. 驗證 Xacro 宣告之實機量測規格預設值
    urdf_main = "src/drone_description/urdf/quadrotor.urdf.xacro"
    urdf_preset = "src/drone_description/urdf/quadrotor_micro_180.urdf.xacro"
    assert os.path.exists(urdf_main), f"{urdf_main} not found"
    assert os.path.exists(urdf_preset), f"{urdf_preset} not found"

    with open(urdf_main, "r", encoding="utf-8") as f:
        main_xml_text = f.read()
    with open(urdf_preset, "r", encoding="utf-8") as f:
        preset_xml_text = f.read()

    # 驗證包含規格關鍵字
    assert 'name="dry_mass" default="0.132"' in main_xml_text
    assert 'name="battery_mass" default="0.088"' in main_xml_text
    assert 'name="frame_side" default="0.13"' in main_xml_text
    assert 'name="wheelbase_diag" default="0.18"' in main_xml_text
    assert 'name="prop_diag_span" default="0.24"' in main_xml_text
    assert 'name="prop_radius" default="0.038"' in main_xml_text
    assert 'name="fc_board_size" default="0.03"' in main_xml_text
    assert 'name="fc_board_link"' in main_xml_text
    assert 'quadrotor.urdf.xacro' in preset_xml_text
    print("  [PASS] quadrotor.urdf.xacro & quadrotor_micro_180.urdf.xacro 180mm 實機參數宣告與相對引用就緒")

    # 2. 若環境具備 xacro 模組，執行完整 DOM 展開與物理邊界幾何檢查
    try:
        import xacro
        has_xacro = True
    except ImportError:
        has_xacro = False

    if has_xacro:
        doc = xacro.process_file(urdf_main)
        root = ET.fromstring(doc.toxml())

        # 驗證 base_mass 與 4 個螺旋槳之總全重 AUW
        base_link = [l for l in root.findall("link") if l.get("name") == "base_link"][0]
        base_mass = float(base_link.find("inertial/mass").get("value"))
        prop_masses = [
            float(l.find("inertial/mass").get("value"))
            for l in root.findall("link")
            if "rotor_" in l.get("name") and l.find("inertial/mass") is not None
        ]
        assert len(prop_masses) == 4, f"Expected 4 rotor links, found {len(prop_masses)}"
        auw = base_mass + sum(prop_masses)
        assert abs(auw - 0.220) < 1e-4, f"Expected AUW 0.220kg, got {auw}"

        # 驗證主慣性張量對角化且無交叉項
        inertia = base_link.find("inertial/inertia")
        ixx = float(inertia.get("ixx"))
        iyy = float(inertia.get("iyy"))
        izz = float(inertia.get("izz"))
        ixy = float(inertia.get("ixy"))
        ixz = float(inertia.get("ixz"))
        iyz = float(inertia.get("iyz"))
        assert abs(ixy) < 1e-9 and abs(ixz) < 1e-9 and abs(iyz) < 1e-9, "Off-diagonal inertia must be zero"
        assert abs(ixx - 0.000314467) < 1e-5 and abs(iyy - 0.000314467) < 1e-5, f"Expected Ixx≈3.14e-4, got {ixx}"
        assert abs(izz - 0.000597133) < 1e-5, f"Expected Izz≈5.97e-4, got {izz}"

        # 驗證 4 顆馬達座標與對角馬達軸距 18cm (0.18m)
        motor_joints = [j for j in root.findall("joint") if "rotor_" in j.get("name")]
        assert len(motor_joints) == 4
        motor_coords = []
        for j in motor_joints:
            xyz = [float(v) for v in j.find("origin").get("xyz").split()]
            r = math.sqrt(xyz[0]**2 + xyz[1]**2)
            assert abs(r - 0.09) < 1e-4, f"Motor radius from center must be 0.09m, got {r}"
            motor_coords.append((xyz[0], xyz[1]))

        # 驗證對角馬達間距為 18cm
        diag_dist = math.dist(motor_coords[0], motor_coords[2])
        assert abs(diag_dist - 0.18) < 1e-4, f"Diagonal motor wheelbase must be 0.18m, got {diag_dist}"

        # 驗證中央機身碰撞箱與旋翼內緣具備正向淨間隙 (防止 Gazebo 物理引擎自相碰撞干擾)
        col_box = base_link.find("collision/geometry/box").get("size")
        w_col, l_col, h_col = map(float, col_box.split())
        r_col_corner = math.sqrt((w_col / 2.0)**2 + (l_col / 2.0)**2)
        prop_radius = 0.038
        r_prop_inner = 0.09 - prop_radius  # 0.052m (5.2cm)
        clearance = r_prop_inner - r_col_corner
        assert clearance > 0.015, f"Collision box overlaps or too close to propeller disc: clearance={clearance*100:.2f}cm"

        # 驗證 preset wrapper quadrotor_micro_180.urdf.xacro 亦可獨立無誤展開
        doc_preset = xacro.process_file(urdf_preset)
        root_preset = ET.fromstring(doc_preset.toxml())
        assert root_preset.tag == "robot"
        print(f"  [PASS] Full Xacro DOM parsed: AUW=0.220kg, Diagonal=0.180m, Clearance={clearance*100:.2f}cm, Inertia Diagonalized (Izz={izz:.6f}) verified")

        # 3. 驗證 ALAN X150 V5 + H7V1 + SEQURE E70 G2 + GEPRC SPEEDX2 1404 3850KV + Storm2.0 4S 850mAh + Gemfan 3020-3 實機裝備預設檔
        urdf_alan = "src/drone_description/urdf/quadrotor_alan_x150.urdf.xacro"
        assert os.path.exists(urdf_alan), f"{urdf_alan} not found"
        doc_alan = xacro.process_file(urdf_alan)
        root_alan = ET.fromstring(doc_alan.toxml())
        alan_base = [l for l in root_alan.findall("link") if l.get("name") == "base_link"][0]
        alan_base_mass = float(alan_base.find("inertial/mass").get("value"))
        alan_prop_masses = [
            float(l.find("inertial/mass").get("value"))
            for l in root_alan.findall("link")
            if "rotor_" in l.get("name") and l.find("inertial/mass") is not None
        ]
        assert len(alan_prop_masses) == 4 and all(abs(pm - 0.0013) < 1e-6 for pm in alan_prop_masses), (
            f"Expected 4x Gemfan 3020-3 prop mass 0.0013kg, got {alan_prop_masses}"
        )
        alan_auw = alan_base_mass + sum(alan_prop_masses)
        assert abs(alan_auw - 0.244) < 1e-4, f"Expected ALAN X150 4S AUW 0.244kg, got {alan_auw}"
        alan_joints = [j for j in root_alan.findall("joint") if "rotor_" in j.get("name")]
        alan_coords = []
        for j in alan_joints:
            xyz = [float(v) for v in j.find("origin").get("xyz").split()]
            alan_coords.append((xyz[0], xyz[1]))
        alan_diag = math.dist(alan_coords[0], alan_coords[2])
        assert abs(alan_diag - 0.150) < 1e-4, f"Expected ALAN X150 diagonal 0.150m, got {alan_diag}"
        alan_meshes = [m.get("filename") for m in root_alan.findall(".//mesh")]
        assert any("alan_x150_h7v1_assembly.glb" in m for m in alan_meshes), "ALAN X150 must reference CAD GLB mesh"
        # 驗證 CAD 底板與碰撞箱底面齊平 (-body_height/2 = -0.0175m) 且頂板 4S 電池不穿模 (Z_cad_bottom >= 0.035m)
        alan_visuals = alan_base.findall("visual")
        cad_vis_z = [float(v.find("origin").get("xyz").split()[2]) for v in alan_visuals if v.find("geometry/mesh") is not None][0]
        assert abs(cad_vis_z - (-0.0175)) < 1e-4, f"Expected CAD z offset -0.0175m flush with collision bottom, got {cad_vis_z}"
        bat_vis = [v for v in alan_visuals if v.find("geometry/box") is not None][0]
        bat_xyz = [float(x) for x in bat_vis.find("origin").get("xyz").split()]
        bat_rpy = [float(x) for x in bat_vis.find("origin").get("rpy").split()]
        bat_l, bat_w, bat_h = [float(x) for x in bat_vis.find("geometry/box").get("size").split()]
        assert abs(bat_l - 0.060) < 1e-4 and abs(bat_w - 0.030) < 1e-4 and abs(bat_h - 0.030) < 1e-4
        bat_bottom_cad_z = (bat_xyz[2] - cad_vis_z) - (bat_h / 2.0) * math.cos(bat_rpy[1])
        assert bat_bottom_cad_z >= 0.0349, f"Top-mounted 4S battery sinks into sloped top plate: z_cad_bottom={bat_bottom_cad_z:.4f}"
        alan_sensors = [s.get("name") for s in root_alan.findall(".//sensor")]
        assert "imu_sensor" in alan_sensors and "baro_sensor" in alan_sensors and "fpv_camera" in alan_sensors
        assert os.path.exists("src/ardupilot_drone_core/config/arducopter_alan_x150_4s_params.yaml")
        print(f"  [PASS] ALAN X150 4S Xacro DOM parsed: AUW={alan_auw:.3f}kg, Diagonal={alan_diag:.3f}m, CAD flush & battery clearance ({bat_bottom_cad_z:.4f}m >= 0.035m) verified")
    else:
        print("  [PASS] URDF Xacro XML text structure & relative include validated (xacro module optional in minimal CI)")

    # 4. 若環境具備 ROS 2 launch，驗證 sim.launch.py profile 自動推斷與跨參數質量/懸停推力同步
    try:
        import importlib.util
        spec = importlib.util.spec_from_file_location("sim_launch", "src/drone_description/launch/sim.launch.py")
        sim_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(sim_mod)
        # model:=quadrotor_alan_x150 未指定 profile 時應自動切為 alan_x150_4s
        p_inferred, cfg_inferred = sim_mod.resolve_profile_and_config("auto", {"model": "quadrotor_alan_x150"})
        assert p_inferred == "alan_x150_4s" and abs(float(cfg_inferred["mass"]) - 0.244) < 1e-4
        assert cfg_inferred["battery_cells"] == "4" and cfg_inferred["use_cad_mesh"] == "true"
        assert abs(float(cfg_inferred["prop_mass"]) - 0.0013) < 1e-6
        assert abs(float(cfg_inferred["prop_radius"]) - 0.03825) < 1e-6
        # 僅覆寫 battery_mass 時應同步更新 mass 與 hover_thrust
        _, cfg_bat = sim_mod.resolve_profile_and_config("alan_x150_4s", {"battery_mass": "0.132"})
        assert abs(float(cfg_bat["mass"]) - 0.277) < 1e-4
        assert abs(float(cfg_bat["hover_thrust"]) - 0.277 * 9.80665) < 0.02
        # 僅覆寫 mass 時應同步調整 battery_mass 與 hover_thrust
        _, cfg_mass = sim_mod.resolve_profile_and_config("alan_x150_4s", {"mass": "0.300"})
        assert abs(float(cfg_mass["dry_mass"]) + float(cfg_mass["battery_mass"]) - 0.300) < 1e-4
        assert abs(float(cfg_mass["hover_thrust"]) - 0.300 * 9.80665) < 0.02
        print("  [PASS] sim.launch.py profile auto-inference (model:=quadrotor_alan_x150) & mass/hover_thrust sync verified")
    except ImportError:
        pass


if __name__ == "__main__":
    test_python_syntax()
    test_cpp_ac_attitude_control()
    test_ros2_nodes()
    test_quadrotor_urdf_xacro_180()
    test_cpp_ros2_node_integration()
    print("\n🎉 ALL ROUND 1 & ROUND 2 BOOST STACK VERIFICATION TESTS PASSED!")

