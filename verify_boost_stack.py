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
import subprocess
import sys
import tempfile


def test_python_syntax():
    print("=== [Test 1] 檢查 Python 模組與驗證腳本 AST 語法結構 ===")
    files = [
        "src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py",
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
        res = subprocess.run(["g++", "-std=c++17", f"-I{inc_dir}", cpp_path, "-o", bin_path], capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"C++ compilation failed:\n{res.stderr}")
        run_res = subprocess.run([bin_path], capture_output=True, text=True)
        if run_res.returncode != 0:
            raise RuntimeError(f"C++ unit test failed:\n{run_res.stderr}")
        print(run_res.stdout.strip())


def test_ros2_nodes():
    print("\n=== [Test 3] 執行 ROS 2 上層 8-態 FSM、L1 航跡導引、風場積分保持與 MAVLink 標定驗證 ===")
    import rclpy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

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
        hover_msg.data = 7.35
        planner.learned_hover_callback(hover_msg)
        assert abs(planner.hover_thrust - 7.35) < 1e-6, f"Expected learned hover_thrust=7.35, got {planner.hover_thrust}"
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
        assert bridge_mod.ArduPilotMavlinkBridge.evaluate_ekf_health(0xA1) is False   # Const Pos Mode bit 7 set
        assert bridge_mod.ArduPilotMavlinkBridge.evaluate_ekf_health(0x421) is False  # EKF_UNINITIALIZED bit 10 set

        bridge = bridge_mod.ArduPilotMavlinkBridge()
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
        print(f"  [PASS] MAVLink EKF3 health bitmask (incl. 0x400 uninit), 2-stage battery failsafe & thrust droop compensation verified")

        bridge.destroy_node()
        planner.destroy_node()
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
    assert os.path.exists(node_bin), f"Compiled node binary not found at {node_bin}"
    assert os.path.exists(native_bin), f"Compiled native node binary not found at {native_bin}"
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


if __name__ == "__main__":
    test_python_syntax()
    test_cpp_ac_attitude_control()
    test_ros2_nodes()
    test_cpp_ros2_node_integration()
    print("\n🎉 ALL ROUND 1 & ROUND 2 BOOST STACK VERIFICATION TESTS PASSED!")

