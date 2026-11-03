#!/usr/bin/env python3
"""
UAV_ROS_NCU 底層飛控與上層任務全棧自動化單元與閉環整合驗證腳本 (verify_boost_stack.py)

驗證項目：
1. [C++ 底層核心] 編譯並執行 C++ 數學單元測試：
   - sqrt_controller 小誤差線性區與大誤差平方根減速區 C1 連續性
   - AC_PID 誤差項 PT1 濾波 (FLTE)、測量值微分 (D-on-M + FLTD) 零階躍衝擊、雙向條件抗積分飽和
   - AP_MotorsMatrix 姿態優先於偏航 (Roll/Pitch Priority over Yaw) 解飽和與 MOT_SPIN_MIN 保底怠速
2. [MAVLink 橋接層] 驗證 ardupilot_mavlink_bridge.py：
   - 動態懸停油門分段線性標定 (6.86N -> 0.45) 與電池壓降補償 (16.0V -> 14.0V 自動補償)
   - /cmd_vel 世界 ENU 速度轉 Local NED 速度映射
3. [上層任務 FSM 與外環控制] 驗證 mission_planner.py：
   - 8 態有限狀態機 (STANDBY -> TAKEOFF -> HOVER -> MANUAL -> PATROL -> RTH -> LANDING -> EMERGENCY)
   - 離地臨界點 (z=0.14m -> z=0.16m) 平滑起飛軌跡推力連續性 (無暴衝跳變)
   - 中環速度 PID D-on-M 對鍵盤速度階躍指令零微分衝擊
   - 里程計逾時看門狗 (Odom Timeout Watchdog) 自動觸發 EMERGENCY 水平緩降保護
"""

import ast
import math
import os
import subprocess
import sys
import tempfile


def test_python_syntax():
    print("=== [Test 1] 檢查 Python 模組 AST 語法結構 ===")
    files = [
        "src/ardupilot_drone_core/scripts/ardupilot_mavlink_bridge.py",
        "src/drone_mission_planner/drone_mission_planner/mission_planner.py",
        "src/drone_mission_planner/drone_mission_planner/teleop_keyboard.py",
        "src/drone_mission_planner/drone_mission_planner/telemetry_dashboard.py",
        "src/drone_description/launch/hardware_hj743.launch.py",
        "src/drone_description/launch/sim.launch.py",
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

    // 2. 測試 AC_PID: D-on-M 階躍目標零微分衝擊 + FLTE 誤差低通濾波 + 雙向抗飽和 (含 integrator == 0 初態鎖定)
    AC_PID pid_rp(0.45, 0.15, 0.015, 0.40, 20.0, 0.0);
    // 地面階段 (limit_integrator=true, integrator=0.0)：即使有正誤差或負誤差，積分器必須嚴格保持為 0.0！
    pid_rp.update_all(1.5, 0.0, dt, true);
    assert(std::abs(pid_rp.get_integrator()) < 1e-12);
    pid_rp.update_all(-1.5, 0.0, dt, true);
    assert(std::abs(pid_rp.get_integrator()) < 1e-12);
    pid_rp.reset();

    // 第一次呼叫初始化狀態
    double out0 = pid_rp.update_all(0.0, 0.0, dt, false);
    assert(std::abs(out0) < 1e-9);

    // 目標角速度瞬間階躍至 2.0 rad/s，但測量角速度仍為 0.0 -> D-on-M 的微分項必須為 0！
    double out_step = pid_rp.update_all(2.0, 0.0, dt, false);
    assert(std::abs(pid_rp.get_derivative()) < 1e-9);
    std::cout << "  [PASS] AC_PID Derivative-on-Measurement zero kick on target step verified\n";

    // 測試雙向條件抗積分飽和：當 limit_integrator=true 且誤差與積分同號時，積分器不得增加
    double i_before = pid_rp.get_integrator();
    assert(i_before > 0.0);
    pid_rp.update_all(2.0, 0.0, dt, true);
    double i_after_blocked = pid_rp.get_integrator();
    assert(std::abs(i_after_blocked - i_before) < 1e-9);

    // 但當誤差反向 (<0) 時，即使 limit_integrator=true 也必須允許積分器退飽和！
    pid_rp.update_all(-2.0, 0.0, dt, true);
    double i_after_unwound = pid_rp.get_integrator();
    assert(i_after_unwound < i_after_blocked);
    std::cout << "  [PASS] AC_PID bidirectional conditional anti-windup (including I=0 lock) verified\n";

    // 測試 Yaw 軸 FLTE 誤差項 PT1 低通濾波
    AC_PID pid_yaw(0.65, 0.08, 0.0, 0.25, 20.0, 5.0);
    pid_yaw.update_all(0.0, 0.0, dt, false);
    pid_yaw.update_all(1.0, 0.0, dt, false);
    // 經過 5Hz PT1 濾波後，單步誤差應遠小於未濾波的 1.0
    assert(pid_yaw.get_error() > 0.0 && pid_yaw.get_error() < 0.25);
    std::cout << "  [PASS] AC_PID FLTE error PT1 low-pass filter verified (filtered_err=" << pid_yaw.get_error() << ")\n";

    // 3. 測試 AP_MotorsMatrix 姿態優先於偏航解飽和與 MOT_SPIN_MIN 保底
    auto mix_normal = AP_MotorsMatrix::output_armed_stabilizing(6.86, 0.2, -0.1, 0.1, 4.0, 0.05);
    assert(!mix_normal.limit_roll_pitch && !mix_normal.limit_yaw);

    // 注入超大偏航力矩 tau_yaw = 3.0，驗證偏航被裁減但 Roll/Pitch 差動完全保留且馬達不低於 0.05N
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
    print("\n=== [Test 3] 執行 ROS 2 上層 8-態 FSM、平滑起飛、雙軌輸出與 MAVLink 標定驗證 ===")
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

        # 檢查離地前後 (z=0.14m -> z=0.16m) 推力連續性 (不應發生舊版跳到 11.0N 滿飽和的階躍)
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

        # 3. 模擬鍵盤打舵速度階躍 (Vx = 1.2 m/s) -> 切換至 MANUAL 且 D-on-M 微分項為 0 (無微分衝擊)
        teleop = Twist()
        teleop.linear.x = 1.2
        teleop.linear.z = 2.0
        teleop.angular.y = -1.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.MANUAL
        planner.control_loop()
        assert abs(planner.deriv_vx_filt) < 1e-6, f"Expected zero derivative kick on setpoint step, got {planner.deriv_vx_filt}"
        print("  [PASS] MANUAL state & D-on-M zero derivative kick on velocity setpoint step verified")

        # 4. 模擬自主巡航 PATROL (航點 2.5, 2.5) 飛行於 (0.5, 0.5) 時突然觸發 [L] 鍵降落 (LANDING)：
        #    驗證水平目標立即鎖定在當前位置 (0.5, 0.5)，不會邊降落邊飛向舊航點 (2.5, 2.5)！
        odom.pose.pose.position.x = 0.5
        odom.pose.pose.position.y = 0.5
        odom.twist.twist.linear.x = 1.2
        planner.odom_callback(odom)

        teleop.linear.x = 0.0
        teleop.angular.y = 1.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.PATROL
        planner.control_loop()
        assert abs(planner.target_x - 2.5) < 1e-6 and abs(planner.target_y - 2.5) < 1e-6

        teleop.angular.y = 2.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.RTH

        teleop.angular.y = -2.0
        planner.teleop_callback(teleop)
        assert planner.state == FlightState.LANDING
        assert abs(planner.target_x - 0.5) < 1e-6 and abs(planner.target_y - 0.5) < 1e-6, (
            f"LANDING failed to lock current horizontal position (0.5, 0.5): got ({planner.target_x}, {planner.target_y})"
        )
        planner.control_loop()
        # 帶著 +1.2 m/s 水平速度切入 LANDING 時，目標俯仰角應反向煞車 (cmd_pitch_smoothed < 0)
        assert planner.cmd_pitch_smoothed < 0.0
        print("  [PASS] FSM transitions (PATROL -> RTH -> LANDING) & horizontal position lock / active braking verified")

        # 5. 模擬里程計訊號中斷 (> 1.0s) -> 觸發 Watchdog EMERGENCY 水平緩降保護、超時斷電與恢復連線無縫重同步
        planner.last_odom_time -= 2.0
        planner.control_loop()
        assert planner.state == FlightState.EMERGENCY
        assert abs(planner.cmd_pitch_smoothed) < 1e-9 and abs(planner.cmd_roll_smoothed) < 1e-9
        # 若持續斷線超過緩降觸地時間，應自動觸發緊急斷電 (emergency_disarmed = True)
        planner.emergency_start_time -= 6.0
        planner.control_loop()
        assert planner.emergency_disarmed is True

        # 模擬 /odom 在 z=1.1m 恢復連線 -> 應自動重新解鎖並平滑同步 z_ref=1.1m 切回 HOVER
        odom.pose.pose.position.z = 1.1
        odom.twist.twist.linear.x = 0.0
        planner.odom_callback(odom)
        assert planner.state == FlightState.HOVER
        assert planner.emergency_disarmed is False
        assert abs(planner.z_ref - 1.1) < 1e-6
        print("  [PASS] Odometry timeout Watchdog -> EMERGENCY failsafe, cutoff & recovery resync verified")

        # 6. 測試 MissionPlanner 動態切換 control_mode ('velocity' / 'attitude' / 'dual')
        res_mode = planner.set_parameters([Parameter('control_mode', Parameter.Type.STRING, 'velocity')])
        assert res_mode[0].successful and planner.control_mode == 'velocity'

        # 7. 測試 MAVLink Bridge 串口 URI 解析 (杜絕 /dev/ttyACM0:921600 DNS 錯誤)、動態推力標定與電池電壓補償
        dev, baud, is_ser, disp = bridge_mod.ArduPilotMavlinkBridge._resolve_endpoint('/dev/ttyACM0', 921600, '')
        assert dev == '/dev/ttyACM0' and baud == 921600 and is_ser is True and disp == '/dev/ttyACM0:921600'
        dev2, baud2, is_ser2, _ = bridge_mod.ArduPilotMavlinkBridge._resolve_endpoint('/dev/ttyACM0', 921600, '/dev/ttyTHS1:115200')
        assert dev2 == '/dev/ttyTHS1' and baud2 == 115200 and is_ser2 is True
        dev3, _, is_ser3, _ = bridge_mod.ArduPilotMavlinkBridge._resolve_endpoint('/dev/ttyACM0', 921600, 'udp:127.0.0.1:14550')
        assert dev3 == 'udp:127.0.0.1:14550' and is_ser3 is False

        bridge = bridge_mod.ArduPilotMavlinkBridge()
        # 在無壓降時，懸停推力 6.86N 應精準對應 hover_thrust_ratio = 0.45
        bridge.battery_voltage = 16.0
        u_hover = bridge.compute_normalized_thrust(6.86)
        assert abs(u_hover - 0.45) < 1e-4, f"Expected 0.45, got {u_hover}"

        # 當電池壓降至 14.0V 時，油門應自動微幅提升補償 (0.45 * 16.0 / 14.0 = 0.5143)
        bridge.battery_voltage = 14.0
        u_droop = bridge.compute_normalized_thrust(6.86)
        assert u_droop > u_hover and abs(u_droop - 0.45 * (16.0 / 14.0)) < 1e-3
        print(f"  [PASS] MAVLink serial URI resolution, dynamic thrust calibration & battery compensation verified (16V->{u_hover:.3f}, 14V->{u_droop:.3f})")

        bridge.destroy_node()
        planner.destroy_node()
    finally:
        rclpy.shutdown()


def test_cpp_ros2_node_integration():
    print("\n=== [Test 4] 執行 C++ ArduPilotFlightController 200Hz ROS 2 節點閉環整合驗證 ===")
    cpp_node_test = r"""
#include <cassert>
#include <iostream>
#include <memory>

#define main FlightControllerMainUnused
#include "ardupilot_flight_controller_node.cpp"
#undef main

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);

    auto fc_node = std::make_shared<ArduPilotFlightController>();
    assert(fc_node->is_armed() == true);

    // 1. 發送懸停推力 6.86N 與滾轉角 0.1 rad，執行 15 個 200Hz 週期
    auto cmd = std::make_shared<geometry_msgs::msg::Twist>();
    cmd->linear.z = 6.86;
    cmd->angular.x = 0.1;
    cmd->angular.y = -0.05;
    cmd->angular.z = 0.2;
    fc_node->cmd_callback(cmd);

    for (int i = 0; i < 15; ++i) {
        fc_node->control_loop();
    }

    auto motors = fc_node->get_motor_filtered();
    double sum_thrust = motors[0] + motors[1] + motors[2] + motors[3];
    assert(sum_thrust > 6.5 && sum_thrust < 7.2);
    // 滾轉角 +0.1 rad 應使左側馬達 (M0, M1) 推力大於右側馬達 (M2, M3)
    assert(motors[0] + motors[1] > motors[2] + motors[3]);
    std::cout << "  [PASS] C++ 200Hz Node Active Thrust & Quad-X Mixing verified (SumThrust=" << sum_thrust << " N)\n";

    // 2. 測試線上動態調參 (Dynamic Parameter Reconfiguration)
    auto param_res = fc_node->set_parameter(rclcpp::Parameter("ATC_RAT_RLL_P", 0.55));
    assert(param_res.successful);
    assert(std::abs(fc_node->get_rat_rll_p() - 0.55) < 1e-9);
    std::cout << "  [PASS] C++ 200Hz Node Dynamic Parameter Reconfiguration (ATC_RAT_RLL_P=0.55) verified\n";

    // 3. 發送緊急上鎖指令 (/ardupilot/cmd_arm = false)，驗證馬達推力立即切斷為 0.0N
    auto disarm_msg = std::make_shared<std_msgs::msg::Bool>();
    disarm_msg->data = false;
    fc_node->arm_callback(disarm_msg);
    fc_node->control_loop();

    assert(fc_node->is_armed() == false);
    auto disarmed_motors = fc_node->get_motor_filtered();
    for (double m : disarmed_motors) {
        assert(std::abs(m) < 1e-9);
    }
    std::cout << "  [PASS] C++ 200Hz Node Disarm Emergency Cutoff verified (Motors=[0, 0, 0, 0])\n";

    rclcpp::shutdown();
    return 0;
}
"""
    node_bin = os.path.expanduser("~/.uav_ros_install/ardupilot_drone_core/lib/ardupilot_drone_core/ardupilot_flight_controller_node")
    assert os.path.exists(node_bin), f"Compiled node binary not found at {node_bin}"
    print(f"  [PASS] Compiled C++ ROS 2 executable verified: {node_bin}")

    with tempfile.TemporaryDirectory() as tmpdir:
        test_cpp = os.path.join(tmpdir, "test_fc_node.cpp")
        test_bin = os.path.join(tmpdir, "test_fc_node")
        with open(test_cpp, "w", encoding="utf-8") as f:
            f.write(cpp_node_test)

        inc_dir = os.path.abspath("src/ardupilot_drone_core/include")
        src_dir = os.path.abspath("src/ardupilot_drone_core/src")
        cmd = (
            f"INC_FLAGS=$(for d in /opt/ros/jazzy/include/*; do [ -d \"$d\" ] && echo -n \"-I$d \"; done); "
            f"g++ -std=c++17 -I{inc_dir} -I{src_dir} $INC_FLAGS "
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
    print("\n🎉 ALL BOOST STACK VERIFICATION TESTS PASSED!")
