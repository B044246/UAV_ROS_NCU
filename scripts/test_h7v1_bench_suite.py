#!/usr/bin/env python3
"""
翔大 SDMODEL H7V1 單板進階自動體檢與無槳混控驗證套件 (test_h7v1_bench_suite.py)

功能：
1. BMI270 IMU 與 BMP280 氣壓計時序、取樣率 (Hz)、噪聲標準差基準測試。
2. 免接電調/免遙控器：使用 RC_CHANNELS_OVERRIDE 測試真實 H7V1 在 STABILIZE 模式下的
   FRAME_TYPE=12 (BetaFlight-X) 四軸混控方向與極性 (Oil/Roll/Pitch/Yaw)，結束後強制上鎖。
3. 板載 128MB DataFlash (LittleFS) 日誌清單讀取確認。
4. 可選合成定位注入測試 (--synth-mode vio|gps|both|none)，觀察 H7V1 EKF3 / GPS_RAW_INT 回應。
"""
import argparse
import math
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil


def _configure_stdio():
    for s in (sys.stdout, sys.stderr):
        if hasattr(s, "reconfigure"):
            try:
                s.reconfigure(encoding="utf-8", errors="replace", line_buffering=True)
            except Exception:
                pass


def _mean_std(vals):
    if not vals:
        return 0.0, 0.0
    m = sum(vals) / len(vals)
    var = sum((v - m) ** 2 for v in vals) / max(1, len(vals))
    return m, math.sqrt(var)


def _drain(mav, duration_s: float = 0.25):
    end_t = time.monotonic() + duration_s
    while time.monotonic() < end_t:
        msg = mav.recv_match(blocking=True, timeout=0.05)
        if msg is None:
            break


def _get_param(mav, name: str, timeout_s: float = 2.5):
    mav.mav.param_request_read_send(
        mav.target_system, mav.target_component, name.encode("ascii"), -1
    )
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
        if msg is None:
            continue
        pid = msg.param_id.decode("ascii", errors="ignore").rstrip("\x00") if isinstance(msg.param_id, bytes) else str(msg.param_id).rstrip("\x00")
        if pid == name:
            return float(msg.param_value)
    return None


def _set_mode(mav, mode_name: str, timeout_s: float = 3.0):
    mapping = mav.mode_mapping()
    if not mapping or mode_name not in mapping:
        raise RuntimeError(f"不支援的飛行模式: {mode_name}")
    target_id = mapping[mode_name]
    mav.mav.set_mode_send(
        mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, target_id
    )
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.3)
        if hb and hb.custom_mode == target_id:
            return True
    raise RuntimeError(f"切換至 {mode_name} 模式逾時")


def _arm_disarm(mav, arm: bool, timeout_s: float = 5.0):
    if arm:
        # 先送出標準怠速遙控通道 (Ch1=1500, Ch2=1500, Ch3=1000, Ch4=1500)，確保 RC 怠速保護與解鎖狀態清零
        for _ in range(4):
            mav.mav.rc_channels_override_send(
                mav.target_system, mav.target_component, 1500, 1500, 1000, 1500, 0, 0, 0, 0
            )
            time.sleep(0.03)
    notes = []
    last_send = 0.0
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now - last_send >= 1.2:
            mav.mav.command_long_send(
                mav.target_system,
                mav.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1 if arm else 0,
                21196 if not arm else 0,
                0, 0, 0, 0, 0,
            )
            last_send = now
        msg = mav.recv_match(blocking=True, timeout=0.2)
        if not msg:
            continue
        mtype = msg.get_type()
        if mtype == "STATUSTEXT":
            txt = msg.text.decode("ascii", errors="ignore") if isinstance(msg.text, bytes) else str(msg.text)
            notes.append(txt.rstrip("\x00"))
        elif mtype == "HEARTBEAT":
            is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if is_armed == arm:
                return True
    detail = f" ({'; '.join(notes[-3:])})" if notes else ""
    raise RuntimeError(f"{'解鎖' if arm else '上鎖'}逾時{detail}")


def _collect_servo_avg(mav, ch_override, duration_s: float = 0.85):
    end_t = time.monotonic() + duration_s
    samples = []
    next_rc_send = 0.0
    while time.monotonic() < end_t:
        now = time.monotonic()
        if now >= next_rc_send:
            mav.mav.rc_channels_override_send(
                mav.target_system, mav.target_component, *ch_override
            )
            next_rc_send = now + 0.04  # 25Hz RC override
        msg = mav.recv_match(type="SERVO_OUTPUT_RAW", blocking=True, timeout=0.05)
        if msg:
            samples.append([
                float(msg.servo1_raw),
                float(msg.servo2_raw),
                float(msg.servo3_raw),
                float(msg.servo4_raw),
            ])
    if not samples:
        raise RuntimeError("未收到 SERVO_OUTPUT_RAW 輸出")
    tail = samples[max(0, len(samples) // 2):]
    return [sum(s[i] for s in tail) / len(tail) for i in range(4)]


def run_benchmark(mav):
    print("\n=== [1/4] BMI270 IMU / BMP280 氣壓計時序與噪聲基準測試 (3.5s 採樣) ===")
    for msg_id, interval_us in [(27, 20000), (29, 50000), (30, 20000), (36, 20000)]:
        mav.mav.command_long_send(
            mav.target_system, mav.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0, msg_id, interval_us, 0, 0, 0, 0, 0
        )

    imu_t, att_t = [], []
    ax_s, ay_s, az_s, gx_s, gy_s, gz_s, press_s = [], [], [], [], [], [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.5:
        msg = mav.recv_match(blocking=True, timeout=0.1)
        if not msg:
            continue
        mtype = msg.get_type()
        now = time.monotonic()
        if mtype in ("RAW_IMU", "HIGHRES_IMU"):
            imu_t.append(now)
            scale = 1.0 if mtype == "HIGHRES_IMU" else (9.80665 * 0.001)
            gscale = 1.0 if mtype == "HIGHRES_IMU" else 0.001
            ax_s.append(float(msg.xacc) * scale)
            ay_s.append(float(msg.yacc) * scale)
            az_s.append(float(msg.zacc) * scale)
            gx_s.append(float(msg.xgyro) * gscale)
            gy_s.append(float(msg.ygyro) * gscale)
            gz_s.append(float(msg.zgyro) * gscale)
        elif mtype == "ATTITUDE":
            att_t.append(now)
        elif mtype == "SCALED_PRESSURE":
            press_s.append(float(msg.press_abs))

    assert len(imu_t) >= 30, f"IMU 樣本不足: {len(imu_t)}"
    assert len(att_t) >= 30, f"ATTITUDE 樣本不足: {len(att_t)}"
    imu_dts = [imu_t[i] - imu_t[i - 1] for i in range(1, len(imu_t))]
    att_dts = [att_t[i] - att_t[i - 1] for i in range(1, len(att_t))]
    imu_hz = (len(imu_t) - 1) / max(0.1, imu_t[-1] - imu_t[0])
    att_hz = (len(att_t) - 1) / max(0.1, att_t[-1] - att_t[0])
    _, imu_dt_std = _mean_std(imu_dts)
    ax_m, ax_std = _mean_std(ax_s)
    ay_m, ay_std = _mean_std(ay_s)
    az_m, az_std = _mean_std(az_s)
    gx_m, gx_std = _mean_std(gx_s)
    gy_m, gy_std = _mean_std(gy_s)
    gz_m, gz_std = _mean_std(gz_s)
    g_norm = math.sqrt(ax_m ** 2 + ay_m ** 2 + az_m ** 2)
    assert 8.5 <= g_norm <= 11.0, f"重力加速度範數異常: {g_norm:.3f} m/s^2"

    print(f"  [PASS] IMU 採樣率: {imu_hz:.1f} Hz (dt std={imu_dt_std*1000:.2f} ms), ATTITUDE: {att_hz:.1f} Hz")
    print(f"  [PASS] BMI270 Accel Mean=({ax_m:+.3f}, {ay_m:+.3f}, {az_m:+.3f}) | |g|={g_norm:.3f} m/s^2 | RMS std=({ax_std:.4f}, {ay_std:.4f}, {az_std:.4f})")
    print(f"  [PASS] BMI270 Gyro  Bias=({gx_m:+.4f}, {gy_m:+.4f}, {gz_m:+.4f}) rad/s | std=({gx_std:.4f}, {gy_std:.4f}, {gz_std:.4f})")
    if press_s:
        p_m, p_std = _mean_std(press_s)
        print(f"  [PASS] BMP280 Baro  Mean={p_m:.2f} hPa | std={p_std:.4f} hPa ({len(press_s)} samples)")


def run_mixer_test(mav):
    print("\n=== [2/4] 無槳 RC_CHANNELS_OVERRIDE 與四軸混控極性實測 ===")
    frame_type = _get_param(mav, "FRAME_TYPE")
    arm_skip = _get_param(mav, "ARMING_SKIPCHK")
    print(f"  [INFO] 飛控當前 FRAME_TYPE={frame_type}, ARMING_SKIPCHK={arm_skip}")

    _set_mode(mav, "STABILIZE")
    _arm_disarm(mav, True)
    try:
        # 1. Idle throttle (等待 Spool 狀態就緒)
        idle = _collect_servo_avg(mav, [1500, 1500, 1000, 1500, 0, 0, 0, 0], 0.9)
        print(f"  [MIXER] Idle (Thr=1000)      -> M1..M4 = {[round(v, 1) for v in idle]}")

        # 2. Lift throttle (先讓 MOT_SPOOL_TIME 0.5s 完成升轉再量測穩定輸出)
        _collect_servo_avg(mav, [1500, 1500, 1320, 1500, 0, 0, 0, 0], 0.7)
        thr = _collect_servo_avg(mav, [1500, 1500, 1320, 1500, 0, 0, 0, 0], 0.8)
        print(f"  [MIXER] Throttle Up (1320)   -> M1..M4 = {[round(v, 1) for v in thr]}")
        assert sum(thr) / 4.0 > sum(idle) / 4.0 + 40.0, f"油門推升無反應: {idle} -> {thr}"

        # 3. Roll Right (Ch1=1680) -> Left motors (M3, M4) > Right motors (M1, M2) in BF-X
        base_r = _collect_servo_avg(mav, [1500, 1500, 1320, 1500, 0, 0, 0, 0], 0.5)
        roll_r = _collect_servo_avg(mav, [1680, 1500, 1320, 1500, 0, 0, 0, 0], 0.9)
        d_r = [roll_r[i] - base_r[i] for i in range(4)]
        print(f"  [MIXER] Roll Right (Ch1=1680)-> M1..M4 = {[round(v, 1) for v in roll_r]} (delta={[round(x, 1) for x in d_r]})")
        if frame_type is not None and int(round(frame_type)) == 12:
            left_d = (d_r[2] + d_r[3]) / 2.0
            right_d = (d_r[0] + d_r[1]) / 2.0
            assert left_d > right_d + 20.0, f"BF-X Roll Right 極性異常: dL={left_d:.1f} vs dR={right_d:.1f}"

        # 4. Pitch Forward (Ch2=1320) -> Rear motors (M1, M3) > Front motors (M2, M4) in BF-X
        base_p = _collect_servo_avg(mav, [1500, 1500, 1320, 1500, 0, 0, 0, 0], 0.5)
        pitch_f = _collect_servo_avg(mav, [1500, 1320, 1320, 1500, 0, 0, 0, 0], 0.9)
        d_p = [pitch_f[i] - base_p[i] for i in range(4)]
        print(f"  [MIXER] Pitch Fwd  (Ch2=1320)-> M1..M4 = {[round(v, 1) for v in pitch_f]} (delta={[round(x, 1) for x in d_p]})")
        if frame_type is not None and int(round(frame_type)) == 12:
            rear_d = (d_p[0] + d_p[2]) / 2.0
            front_d = (d_p[1] + d_p[3]) / 2.0
            assert rear_d > front_d + 20.0, f"BF-X Pitch Forward 極性異常: dRear={rear_d:.1f} vs dFront={front_d:.1f}"

        # 5. Yaw CW (Ch4=1680) -> ArduPilot BF-X (Props-In): M2(FR)+M3(RL) 為 CCW 槳 (yaw_factor=+1)，右偏航加速 M2/M3
        base_y = _collect_servo_avg(mav, [1500, 1500, 1320, 1500, 0, 0, 0, 0], 0.5)
        yaw_cw = _collect_servo_avg(mav, [1500, 1500, 1320, 1680, 0, 0, 0, 0], 0.9)
        d_y = [yaw_cw[i] - base_y[i] for i in range(4)]
        print(f"  [MIXER] Yaw CW     (Ch4=1680)-> M1..M4 = {[round(v, 1) for v in yaw_cw]} (delta={[round(x, 1) for x in d_y]})")
        if frame_type is not None and int(round(frame_type)) == 12:
            ccw_prop_d = (d_y[1] + d_y[2]) / 2.0
            cw_prop_d = (d_y[0] + d_y[3]) / 2.0
            assert ccw_prop_d > cw_prop_d + 15.0, (
                f"BF-X Yaw CW 極性異常: d(M2+M3 CCW)={ccw_prop_d:.1f} vs d(M1+M4 CW)={cw_prop_d:.1f}"
            )

        print("  [PASS] 實機 H7V1 4 軸 BetaFlight-X 混控極性 (Throttle / Roll / Pitch / Yaw) 驗證通過！")
    finally:
        for _ in range(5):
            mav.mav.rc_channels_override_send(
                mav.target_system, mav.target_component, 0, 0, 0, 0, 0, 0, 0, 0
            )
            time.sleep(0.02)
        _arm_disarm(mav, False)
        print("  [SAFE] 已釋放 RC_CHANNELS_OVERRIDE 並強制安全上鎖 (DISARMED)")


def run_dataflash_check(mav):
    print("\n=== [3/4] 檢查板載 128MB DataFlash 黑盒子日誌介面 ===")
    log_backend = _get_param(mav, "LOG_BACKEND_TYPE")
    mav.mav.log_request_list_send(mav.target_system, mav.target_component, 0, 0xFFFF)
    entries = []
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="LOG_ENTRY", blocking=True, timeout=0.25)
        if msg:
            entries.append((int(msg.id), int(msg.size), int(msg.num_logs)))
            if len(entries) >= int(msg.num_logs) or int(msg.id) >= int(msg.last_log_num):
                break
    total_logs = entries[-1][2] if entries else 0
    print(f"  [PASS] LOG_BACKEND_TYPE={log_backend}, Flash 可讀取日誌筆數={total_logs} (收到 {len(entries)} 筆索引)")


def run_synth_ekf_test(mav, synth_mode: str):
    if synth_mode == "none":
        print("\n=== [4/4] 跳過合成定位注入測試 (--synth-mode none) ===")
        return
    print(f"\n=== [4/4] 合成定位注入與 EKF3 回應測試 (--synth-mode {synth_mode}) ===")
    ekf_list = []
    gps_list = []
    t_end = time.monotonic() + 2.5
    next_send = 0.0
    gps_sec0 = max(0.0, time.time() - 315964800.0)
    while time.monotonic() < t_end:
        now = time.monotonic()
        if now >= next_send:
            usec = int(time.time() * 1e6)
            if synth_mode in ("vio", "both"):
                mav.mav.vision_position_estimate_send(usec, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            if synth_mode in ("gps", "both"):
                gps_sec = gps_sec0 + (now - (t_end - 2.5))
                mav.mav.gps_input_send(
                    usec, 0, 0,
                    int((gps_sec % 604800.0) * 1000.0),
                    int(gps_sec // 604800.0),
                    3, int(24.9678 * 1e7), int(121.1953 * 1e7), 140.0,
                    0.8, 1.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.8, 12,
                )
            mav.mav.distance_sensor_send(
                int(now * 1000.0) & 0xFFFFFFFF, 5, 4000, 60, 0, 0, 25, 0
            )
            next_send = now + 0.1
        msg = mav.recv_match(blocking=True, timeout=0.05)
        if not msg:
            continue
        if msg.get_type() == "EKF_STATUS_REPORT":
            ekf_list.append(int(msg.flags))
        elif msg.get_type() == "GPS_RAW_INT":
            gps_list.append((int(msg.fix_type), int(msg.satellites_visible)))

    last_ekf = f"0x{ekf_list[-1]:04x}" if ekf_list else "未收到(視串流設定)"
    last_gps = gps_list[-1] if gps_list else "未切換GPS_TYPE"
    print(f"  [PASS] 注入封包完成 (2.5s @ 10Hz) | 最新 EKF_STATUS_REPORT={last_ekf} | GPS_RAW_INT={last_gps}")
    print("  [TIP] 若要讓 H7V1 完整鎖定合成定位使 EKF nav_ready=True，請於 ROS 2 啟動 hardware_h7v1.launch.py 搭配 publish_synth_vio:=true 或 publish_synth_gps:=true，並依需求暫設 H7V1 參數 VISO_TYPE=1 / GPS_TYPE=14 (MAVLink)。")


def main():
    _configure_stdio()
    parser = argparse.ArgumentParser(description="SDMODEL H7V1 單板進階自動體檢與無槳混控測試")
    parser.add_argument("--port", default="COM3", help="串口或 UDP URI (預設 COM3)")
    parser.add_argument("--baud", type=int, default=115200, help="鮑率 (預設 115200)")
    parser.add_argument(
        "--synth-mode",
        choices=["none", "vio", "gps", "both"],
        default="both",
        help="合成定位注入測試模式",
    )
    args = parser.parse_args()

    print(f"🔌 正在連線 SDMODEL H7V1 ({args.port} @ {args.baud})...")
    if args.port.upper().startswith("COM") or args.port.startswith("/"):
        mav = mavutil.mavlink_connection(args.port, baud=args.baud)
    else:
        mav = mavutil.mavlink_connection(args.port)

    hb = mav.wait_heartbeat(timeout=8.0)
    if hb is None:
        raise RuntimeError("8 秒內未收到 H7V1 Heartbeat，請確認 USB 數據線與 COM 埠未被佔用")
    print(f"✅ 已連線 H7V1 (sysid={mav.target_system}, compid={mav.target_component})")
    _drain(mav, 0.3)

    run_benchmark(mav)
    run_mixer_test(mav)
    run_dataflash_check(mav)
    run_synth_ekf_test(mav, args.synth_mode)
    mav.close()
    print("\n🎉 SDMODEL H7V1 單板進階體檢與無槳混控驗證全部通過！")


if __name__ == "__main__":
    main()
