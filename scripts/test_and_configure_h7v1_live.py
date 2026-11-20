#!/usr/bin/env python3
"""
翔大 SDMODEL H7V1 (SDMODELH7V1 / ArduCopter 4.7+) 實機連線、裸板參數燒錄、感測器校準與閉環測試腳本
"""
import math
import os
import sys
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil


# 針對 ArduCopter 4.7+ (SDMODELH7V1) 桌面裸板安全測試之完整參數表
BAREBOARD_PARAMS_47 = {
    "SERIAL0_PROTOCOL": 2,
    "SERIAL0_BAUD": 115,
    "SERIAL1_PROTOCOL": 2,
    "SERIAL1_BAUD": 921,
    "SERIAL3_PROTOCOL": 2,
    "SERIAL3_BAUD": 921,
    "SERIAL4_PROTOCOL": 5,
    "SERIAL4_BAUD": 115,
    "SERIAL6_PROTOCOL": 23,
    "SERIAL7_PROTOCOL": 16,
    "COMPASS_ENABLE": 0,
    "COMPASS_USE": 0,
    "COMPASS_USE2": 0,
    "COMPASS_USE3": 0,
    "ARMING_SKIPCHK": -1,
    "FS_THR_ENABLE": 0,
    "FS_GCS_ENABLE": 0,
    "BRD_SAFETY_DEFLT": 0,
    "AHRS_GPS_USE": 0,
    "DISARM_DELAY": 0,
    "BATT_MONITOR": 4,
    "BATT_VOLT_PIN": 10,
    "BATT_CURR_PIN": 11,
    "BATT_VOLT_MULT": 10.1,
    "BATT_FS_LOW_ACT": 0,
    "BATT_FS_CRT_ACT": 0,
    "LOG_BACKEND_TYPE": 1,
    "FRAME_CLASS": 1,
    "FRAME_TYPE": 12,
    "MAV1_EXTRA1": 50,
    "MAV1_EXTRA2": 20,
    "MAV1_EXTRA3": 10,
    "MAV1_POSITION": 50,
    "MAV1_RAW_SENS": 20,
    "MAV1_EXT_STAT": 10,
    "MAV1_RC_CHAN": 20,
    "MAV2_EXTRA1": 50,
    "MAV2_EXTRA2": 20,
    "MAV2_EXTRA3": 10,
    "MAV2_POSITION": 50,
    "MAV2_RAW_SENS": 20,
    "MAV2_EXT_STAT": 10,
    "MAV2_RC_CHAN": 20,
}


def set_param_verified(conn, name: str, value: float, retries: int = 4) -> float:
    for _ in range(retries):
        conn.mav.param_set_send(
            conn.target_system,
            conn.target_component,
            name.encode("ascii"),
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        t0 = time.time()
        while time.time() - t0 < 0.6:
            msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
            if msg and msg.param_id.strip("\x00") == name:
                return float(msg.param_value)
    raise RuntimeError(f"Failed to set parameter {name}={value}")


def request_streams(conn):
    intervals = [
        (mavutil.mavlink.MAVLINK_MSG_ID_RAW_IMU, 20000),          # 50Hz
        (mavutil.mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE, 100000), # 10Hz
        (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 20000),         # 50Hz
        (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 50000), # 20Hz
        (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 100000),      # 10Hz
        (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 100000), # 10Hz
        (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50000), # 20Hz
    ]
    for msg_id, us in intervals:
        conn.mav.command_long_send(
            conn.target_system,
            conn.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            msg_id,
            us,
            0, 0, 0, 0, 0,
        )


def wait_for_connection(port: str, baud: int = 115200, timeout: float = 20.0):
    t_start = time.time()
    while time.time() - t_start < timeout:
        try:
            conn = mavutil.mavlink_connection(port, baud=baud)
            hb = conn.wait_heartbeat(timeout=4.0)
            if hb:
                return conn, hb
            conn.close()
        except Exception:
            time.sleep(0.5)
    raise RuntimeError(f"Timeout waiting for MAVLink heartbeat on {port}")


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM3"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    print(f"=== [1/6] 正在連接翔大 H7V1 實體飛控 ({port} @ {baud} bps) ===")
    conn, hb = wait_for_connection(port, baud)
    print(
        f"  [PASS] 收到 MAVLink Heartbeat! System ID={conn.target_system}, "
        f"Component ID={conn.target_component}, MAV Type={hb.type}, Autopilot={hb.autopilot}"
    )

    # 請求飛控韌體版本資訊
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
        0,
        mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION,
        0, 0, 0, 0, 0, 0,
    )
    t0 = time.time()
    while time.time() - t0 < 2.0:
        m = conn.recv_match(type=["AUTOPILOT_VERSION", "STATUSTEXT"], blocking=True, timeout=0.3)
        if m:
            if m.get_type() == "STATUSTEXT":
                print(f"  [FCU STATUSTEXT] {m.text}")
            elif m.get_type() == "AUTOPILOT_VERSION":
                sw = m.flight_sw_version
                major = (sw >> 24) & 0xFF
                minor = (sw >> 16) & 0xFF
                patch = (sw >> 8) & 0xFF
                print(
                    f"  [PASS] 韌體版本確認: ArduCopter V{major}.{minor}.{patch} "
                    f"(Board Version={m.board_version}, VID=0x{m.vendor_id:04x}, PID=0x{m.product_id:04x})"
                )

    print("\n=== [2/6] 寫入並驗證 H7V1 桌面裸板安全測試參數 (ArduCopter 4.7+) ===")
    for k, v in BAREBOARD_PARAMS_47.items():
        actual = set_param_verified(conn, k, v)
        print(f"  [PARAM OK] {k:<20} = {actual:g}")

    print("\n=== [3/6] 執行桌面單點水平加速度計校準 (Simple Accel Cal) 與氣壓計歸零 ===")
    # 1) Simple Accel Calibration (param5 = 4, 必須單獨發送，因 ArduPilot handle_preflight_calibration 為 if-else 分支)
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
        0,
        0, 0, 0, 0, 4, 0, 0,
    )
    t0 = time.time()
    while time.time() - t0 < 3.0:
        m = conn.recv_match(type=["COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=0.4)
        if m:
            if m.get_type() == "STATUSTEXT":
                print(f"  [ACCEL CAL STATUSTEXT] {m.text}")
            elif m.get_type() == "COMMAND_ACK":
                print(f"  [ACCEL CAL ACK] cmd={m.command} result={m.result}")

    # 2) Barometer Calibration (param3 = 1)
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
        0,
        0, 0, 1, 0, 0, 0, 0,
    )
    t0 = time.time()
    while time.time() - t0 < 2.5:
        m = conn.recv_match(type=["COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=0.4)
        if m:
            if m.get_type() == "STATUSTEXT":
                print(f"  [BARO CAL STATUSTEXT] {m.text}")
            elif m.get_type() == "COMMAND_ACK":
                print(f"  [BARO CAL ACK] cmd={m.command} result={m.result}")

    print("\n=== [4/6] 重啟 H7V1 飛控使機架 (Quad BetaFlight-X) 與無羅盤配置生效 ===")
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
        0,
        1, 0, 0, 0, 0, 0, 0,
    )
    conn.close()
    time.sleep(4.0)

    conn, hb = wait_for_connection(port, baud, timeout=25.0)
    print(f"  [PASS] H7V1 重啟後自動重連成功! (System ID={conn.target_system})")
    request_streams(conn)

    print("\n=== [5/6] 讀取 H7V1 實機感測器遙測 (BMI270 IMU、BMP280 氣壓計、姿態、EKF3、PWM) ===")
    telemetry = {}
    status_texts = []
    t0 = time.time()
    while time.time() - t0 < 6.0:
        msg = conn.recv_match(blocking=True, timeout=0.2)
        if not msg:
            continue
        mtype = msg.get_type()
        if mtype == "STATUSTEXT":
            status_texts.append(msg.text)
            print(f"  [STATUSTEXT] {msg.text}")
        elif mtype == "RAW_IMU":
            scale_acc = 9.80665 * 0.001
            telemetry["imu_ax"] = msg.xacc * scale_acc
            telemetry["imu_ay"] = -msg.yacc * scale_acc
            telemetry["imu_az"] = -msg.zacc * scale_acc
            telemetry["imu_gx"] = msg.xgyro * 0.001
            telemetry["imu_gy"] = -msg.ygyro * 0.001
            telemetry["imu_gz"] = -msg.zgyro * 0.001
        elif mtype == "SCALED_PRESSURE":
            telemetry["press_abs_hpa"] = msg.press_abs
            telemetry["temp_c"] = msg.temperature * 0.01
        elif mtype == "ATTITUDE":
            telemetry["roll_deg"] = math.degrees(msg.roll)
            telemetry["pitch_deg"] = math.degrees(-msg.pitch)
            telemetry["yaw_deg"] = math.degrees(msg.yaw)
        elif mtype == "SERVO_OUTPUT_RAW":
            telemetry["pwms"] = [msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw]
        elif mtype == "SYS_STATUS":
            telemetry["vbat_mv"] = msg.voltage_battery
        elif mtype == "EKF_STATUS_REPORT":
            telemetry["ekf_flags"] = msg.flags

    print(f"  [SENSOR] BMI270 IMU (FLU) : ax={telemetry.get('imu_ax', 0):.3f}, ay={telemetry.get('imu_ay', 0):.3f}, az={telemetry.get('imu_az', 0):.3f} m/s^2")
    print(f"  [SENSOR] BMI270 Gyro (FLU): gx={telemetry.get('imu_gx', 0):.4f}, gy={telemetry.get('imu_gy', 0):.4f}, gz={telemetry.get('imu_gz', 0):.4f} rad/s")
    print(f"  [SENSOR] BMP280 Barometer : P={telemetry.get('press_abs_hpa', 0):.2f} hPa, Temp={telemetry.get('temp_c', 0):.2f} °C")
    print(f"  [SENSOR] Attitude         : Roll={telemetry.get('roll_deg', 0):.2f}°, Pitch={telemetry.get('pitch_deg', 0):.2f}°, Yaw={telemetry.get('yaw_deg', 0):.2f}°")
    print(f"  [SENSOR] EKF3 Status Flags: 0x{telemetry.get('ekf_flags', 0):04x}")
    print(f"  [SENSOR] M1~M4 PWM (Disarm): {telemetry.get('pwms', [])} µs")

    assert abs(telemetry.get("imu_az", 0.0) - 9.80665) < 1.5, f"BMI270 Z-accel out of range: {telemetry.get('imu_az')}"
    assert 800.0 < telemetry.get("press_abs_hpa", 0.0) < 1150.0, f"BMP280 pressure out of range: {telemetry.get('press_abs_hpa')}"
    assert (telemetry.get("ekf_flags", 0) & 0x01) != 0, f"EKF3 attitude bit not set: 0x{telemetry.get('ekf_flags', 0):04x}"

    print("\n=== [6/6] 測試飛行模式切換 (STABILIZE / ALT_HOLD) 與桌面裸板安全解鎖/上鎖 (標準 param2=0) ===")
    mode_map = conn.mode_mapping()
    for target_mode in ["ALT_HOLD", "STABILIZE"]:
        if target_mode in mode_map:
            conn.mav.set_mode_send(
                conn.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_map[target_mode],
            )
            mode_switched = False
            t0 = time.time()
            while time.time() - t0 < 2.0:
                hb = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=0.3)
                if hb and hb.custom_mode == mode_map[target_mode]:
                    print(f"  [PASS] 飛行模式成功切換為: {target_mode} (mode_id={hb.custom_mode})")
                    mode_switched = True
                    break
            assert mode_switched, f"Failed to switch mode to {target_mode}"

    # 測試桌面裸板標準解鎖 (ARM, param2=0，與 Mission Planner 及 ROS 2 /ardupilot/cmd_arm 完全一致)
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0,
    )
    armed_ok = False
    armed_pwms = None
    t0 = time.time()
    while time.time() - t0 < 3.0:
        m = conn.recv_match(type=["HEARTBEAT", "SERVO_OUTPUT_RAW", "STATUSTEXT", "COMMAND_ACK"], blocking=True, timeout=0.3)
        if not m:
            continue
        if m.get_type() == "STATUSTEXT":
            print(f"  [ARM STATUSTEXT] {m.text}")
        elif m.get_type() == "HEARTBEAT":
            if bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                armed_ok = True
        elif m.get_type() == "SERVO_OUTPUT_RAW" and armed_ok:
            armed_pwms = [m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw]
            if any(p > 1000 for p in armed_pwms):
                break

    assert armed_ok and armed_pwms and any(p > 1000 for p in armed_pwms), (
        f"Expected ARMED=True and idle PWM > 1000, got ARMED={armed_ok}, PWM={armed_pwms}"
    )
    print(f"  [PASS] 裸板解鎖狀態: ARMED={armed_ok}, M1~M4 怠速 PWM={armed_pwms} µs")

    # 立即上鎖 (DISARM)
    conn.mav.command_long_send(
        conn.target_system,
        conn.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0, 21196, 0, 0, 0, 0, 0,
    )
    disarmed_ok = False
    disarmed_pwms = None
    t0 = time.time()
    while time.time() - t0 < 3.0:
        m = conn.recv_match(type=["HEARTBEAT", "SERVO_OUTPUT_RAW"], blocking=True, timeout=0.3)
        if not m:
            continue
        if m.get_type() == "HEARTBEAT":
            if not bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                disarmed_ok = True
        elif m.get_type() == "SERVO_OUTPUT_RAW" and disarmed_ok:
            disarmed_pwms = [m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw]
            if all(p <= 1000 for p in disarmed_pwms):
                break

    assert disarmed_ok and disarmed_pwms and all(p <= 1000 for p in disarmed_pwms), (
        f"Expected DISARMED=True and PWM <= 1000, got DISARMED={disarmed_ok}, PWM={disarmed_pwms}"
    )
    print(f"  [PASS] 裸板上鎖狀態: DISARMED={disarmed_ok}, M1~M4 停止 PWM={disarmed_pwms} µs")
    conn.close()
    print("\n✅ 翔大 SDMODEL H7V1 實體飛控所有硬體與韌體測試全部通過！")


if __name__ == "__main__":
    main()
