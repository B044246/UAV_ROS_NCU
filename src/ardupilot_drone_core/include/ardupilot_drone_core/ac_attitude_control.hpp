#ifndef ARDUPILOT_DRONE_CORE__AC_ATTITUDE_CONTROL_HPP_
#define ARDUPILOT_DRONE_CORE__AC_ATTITUDE_CONTROL_HPP_

#include <cmath>
#include <algorithm>
#include <array>

namespace ardupilot_core {

/**
 * @brief ArduPilot AP_Math::sqrt_controller 平方根比例控制器
 * 
 * 當誤差較小時表現為線性 P 控制器 (rate = p * error)；
 * 當誤差較大時平滑過渡至平方根減速曲線 v = sqrt(2 * a_max * |error|)，
 * 防止大角度姿態階躍指令造成角加速度過大與馬達飽和翻覆。
 */
inline double sqrt_controller(double error, double p, double second_ord_lim, double dt) {
    double correction_rate = 0.0;
    if (second_ord_lim <= 0.0) {
        correction_rate = error * p;
    } else if (p <= 0.0) {
        if (error > 0.0) {
            correction_rate = std::sqrt(2.0 * second_ord_lim * error);
        } else if (error < 0.0) {
            correction_rate = -std::sqrt(2.0 * second_ord_lim * (-error));
        } else {
            correction_rate = 0.0;
        }
    } else {
        // 計算線性區與平方根減速區的轉折距離 (linear_dist)
        double linear_dist = second_ord_lim / (p * p);
        if (error > linear_dist) {
            correction_rate = std::sqrt(2.0 * second_ord_lim * (error - (linear_dist * 0.5)));
        } else if (error < -linear_dist) {
            correction_rate = -std::sqrt(2.0 * second_ord_lim * (-error - (linear_dist * 0.5)));
        } else {
            correction_rate = error * p;
        }
    }
    if (dt > 0.0) {
        return std::clamp(correction_rate, -std::abs(error) / dt, std::abs(error) / dt);
    }
    return correction_rate;
}

/**
 * @brief ArduPilot AC_PID 角速度內環控制器 (含 E-term / D-term PT1 低通濾波、前饋 FF 與雙向抗積分飽和)
 */
class AC_PID {
public:
    AC_PID(
        double kp = 0.45,
        double ki = 0.15,
        double kd = 0.015,
        double imax = 0.4,
        double fltd_hz = 20.0,
        double flte_hz = 0.0,
        double ff = 0.0)
        : kp_(kp), ki_(ki), kd_(kd), imax_(imax), fltd_hz_(fltd_hz), flte_hz_(flte_hz), ff_(ff) {}

    void set_gains(
        double kp,
        double ki,
        double kd,
        double imax,
        double fltd_hz = 20.0,
        double flte_hz = 0.0,
        double ff = 0.0)
    {
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
        imax_ = imax;
        fltd_hz_ = fltd_hz;
        flte_hz_ = flte_hz;
        ff_ = ff;
    }

    void reset() {
        integrator_ = 0.0;
        error_filtered_ = 0.0;
        derivative_filtered_ = 0.0;
        prev_measurement_ = 0.0;
        initialized_ = false;
    }

    double get_integrator() const { return integrator_; }
    double get_error() const { return error_filtered_; }
    double get_derivative() const { return derivative_filtered_; }

    /**
     * @brief 計算角速度內環 PID 輸出 (支援 FLTE 誤差低通濾波 + Derivative on Measurement 避免目標階躍微分衝擊)
     */
    double update_all(double target_rate, double measured_rate, double dt, bool limit_integrator = false) {
        if (dt <= 0.0 || dt > 0.5) {
            return 0.0;
        }

        double raw_error = target_rate - measured_rate;

        // 0. 誤差項 PT1 低通濾波器 (FLTE，特別針對 Yaw 軸抑制高頻偏航抖動)
        if (!initialized_) {
            error_filtered_ = raw_error;
        } else if (flte_hz_ > 0.0) {
            double rc_e = 1.0 / (2.0 * M_PI * std::max(0.5, flte_hz_));
            double alpha_e = dt / (rc_e + dt);
            error_filtered_ += alpha_e * (raw_error - error_filtered_);
        } else {
            error_filtered_ = raw_error;
        }

        // 1. P 項 (比例項) 與 FF 項 (前饋項)
        double p_out = kp_ * error_filtered_;
        double ff_out = ff_ * target_rate;

        // 2. I 項 (積分項 + 雙向條件抗飽和 Conditional Clamping)
        if (ki_ > 0.0) {
            bool block_pos = limit_integrator && (error_filtered_ > 0.0) && (integrator_ >= 0.0);
            bool block_neg = limit_integrator && (error_filtered_ < 0.0) && (integrator_ <= 0.0);
            if (!block_pos && !block_neg) {
                integrator_ += ki_ * error_filtered_ * dt;
                integrator_ = std::clamp(integrator_, -imax_, imax_);
            }
        } else {
            integrator_ = 0.0;
        }

        // 3. D 項 (對實際測量角速度取負微分，並通過 PT1 一階低通濾波器 FLTD)
        double d_out = 0.0;
        if (!initialized_) {
            prev_measurement_ = measured_rate;
            derivative_filtered_ = 0.0;
            initialized_ = true;
        } else if (kd_ > 0.0) {
            double raw_deriv = -(measured_rate - prev_measurement_) / dt;
            prev_measurement_ = measured_rate;

            // PT1 低通濾波器: alpha = dt / (RC + dt), RC = 1 / (2 * pi * f_cut)
            double rc = 1.0 / (2.0 * M_PI * std::max(1.0, fltd_hz_));
            double alpha = dt / (rc + dt);
            derivative_filtered_ += alpha * (raw_deriv - derivative_filtered_);
            d_out = kd_ * derivative_filtered_;
        } else {
            prev_measurement_ = measured_rate;
            derivative_filtered_ = 0.0;
        }

        return p_out + integrator_ + d_out + ff_out;
    }

    /**
     * @brief 計算角速度內環 PID 輸出並疊加角加速度前饋 (Angular Acceleration Feedforward: k_aff * alpha_target)
     */
    double update_with_accel_ff(
        double target_rate,
        double measured_rate,
        double dt,
        bool limit_integrator = false,
        double target_ang_accel = 0.0,
        double k_aff = 0.0)
    {
        double base_out = update_all(target_rate, measured_rate, dt, limit_integrator);
        return base_out + (k_aff * target_ang_accel);
    }

private:
    double kp_;
    double ki_;
    double kd_;
    double imax_;
    double fltd_hz_;
    double flte_hz_;
    double ff_;

    double integrator_ = 0.0;
    double error_filtered_ = 0.0;
    double derivative_filtered_ = 0.0;
    double prev_measurement_ = 0.0;
    bool initialized_ = false;
};

/**
 * @brief ArduPilot AP_Motors::SpoolState 五態馬達軟啟動與減速狀態機
 * 
 * 完整對標 ArduCopter 官方馬達狀態機，防止解鎖瞬間全出力爆衝或觸地停槳過猛：
 * 0. SHUT_DOWN          : 已上鎖斷電 (0.0 N)
 * 1. SPIN_WHEN_ARMED    : 已解鎖地面怠速待命 (輸出 mot_spin_armed 怠速推力)
 * 2. SPOOLING_UP        : 軟啟動線性爬升斜坡 (0 -> 1.0，耗時 spool_up_time 秒)
 * 3. THROTTLE_UNLIMITED : 正常飛行完全控制狀態 (envelope = 1.0)
 * 4. SPOOLING_DOWN      : 降落/收油門平滑減速斜坡 (1.0 -> 0.0)
 */
enum class MotorSpoolState : int {
    SHUT_DOWN = 0,
    SPIN_WHEN_ARMED = 1,
    SPOOLING_UP = 2,
    THROTTLE_UNLIMITED = 3,
    SPOOLING_DOWN = 4
};

inline const char* spool_state_to_string(MotorSpoolState state) {
    switch (state) {
        case MotorSpoolState::SHUT_DOWN: return "SHUT_DOWN";
        case MotorSpoolState::SPIN_WHEN_ARMED: return "SPIN_WHEN_ARMED";
        case MotorSpoolState::SPOOLING_UP: return "SPOOLING_UP";
        case MotorSpoolState::THROTTLE_UNLIMITED: return "THROTTLE_UNLIMITED";
        case MotorSpoolState::SPOOLING_DOWN: return "SPOOLING_DOWN";
        default: return "UNKNOWN";
    }
}

class AP_SpoolStateMachine {
public:
    AP_SpoolStateMachine(double spool_up_time = 0.5, double spool_down_time = 0.3)
        : spool_up_time_(std::max(0.05, spool_up_time)),
          spool_down_time_(std::max(0.05, spool_down_time)) {}

    void set_times(double spool_up_time, double spool_down_time = 0.3) {
        spool_up_time_ = std::max(0.05, spool_up_time);
        spool_down_time_ = std::max(0.05, spool_down_time);
    }

    void reset() {
        state_ = MotorSpoolState::SHUT_DOWN;
        spool_progress_ = 0.0;
    }

    MotorSpoolState get_state() const { return state_; }
    double get_progress() const { return spool_progress_; }

    /**
     * @brief 更新馬達軟啟動狀態機並回傳推力包絡線比例 [0.0 ~ 1.0]
     * @param armed         是否已安全解鎖
     * @param throttle_req  上層是否請求有效起飛/飛行推力 (target_thrust > mot_spin_min)
     * @param dt            控制週期 (s)
     * @param instant_ready 若為 true，解鎖且請求推力時直接進入 THROTTLE_UNLIMITED (供快速步階測試)
     */
    MotorSpoolState update(bool armed, bool throttle_req, double dt, bool instant_ready = false) {
        if (!armed) {
            state_ = MotorSpoolState::SHUT_DOWN;
            spool_progress_ = 0.0;
            return state_;
        }

        if (instant_ready && throttle_req) {
            state_ = MotorSpoolState::THROTTLE_UNLIMITED;
            spool_progress_ = 1.0;
            return state_;
        }

        if (throttle_req) {
            if (state_ == MotorSpoolState::SHUT_DOWN ||
                state_ == MotorSpoolState::SPIN_WHEN_ARMED ||
                state_ == MotorSpoolState::SPOOLING_DOWN)
            {
                state_ = MotorSpoolState::SPOOLING_UP;
            }
            if (state_ == MotorSpoolState::SPOOLING_UP) {
                spool_progress_ += dt / spool_up_time_;
                if (spool_progress_ >= 1.0) {
                    spool_progress_ = 1.0;
                    state_ = MotorSpoolState::THROTTLE_UNLIMITED;
                }
            }
        } else {
            if (state_ == MotorSpoolState::THROTTLE_UNLIMITED ||
                state_ == MotorSpoolState::SPOOLING_UP)
            {
                state_ = MotorSpoolState::SPOOLING_DOWN;
            }
            if (state_ == MotorSpoolState::SPOOLING_DOWN) {
                spool_progress_ -= dt / spool_down_time_;
                if (spool_progress_ <= 0.0) {
                    spool_progress_ = 0.0;
                    state_ = MotorSpoolState::SPIN_WHEN_ARMED;
                }
            } else {
                spool_progress_ = 0.0;
                state_ = MotorSpoolState::SPIN_WHEN_ARMED;
            }
        }
        return state_;
    }

private:
    double spool_up_time_ = 0.5;
    double spool_down_time_ = 0.3;
    double spool_progress_ = 0.0;
    MotorSpoolState state_ = MotorSpoolState::SHUT_DOWN;
};

/**
 * @brief ArduCopter MOT_THST_HOVER_LEARN 線上自適應懸停推力學習器
 * 
 * 當無人機處於空中準穩態懸停 (|vz| < 0.15 m/s, |az| < 0.5 m/s^2, |roll/pitch| < 10 deg, z > 0.4 m) 時，
 * 透過一階低通濾波器線上估測真實所需的基礎懸停總推力 F_hover_est，自動補償載重增減與氣動差異。
 */
class HoverThrustLearner {
public:
    HoverThrustLearner(double nominal_hover_thrust = 6.86, double time_constant_sec = 4.0)
        : nominal_hover_(nominal_hover_thrust),
          learned_hover_(nominal_hover_thrust),
          tau_(std::max(0.5, time_constant_sec)) {}

    void reset(double nominal_hover_thrust) {
        nominal_hover_ = nominal_hover_thrust;
        learned_hover_ = nominal_hover_thrust;
    }

    double get_learned_hover_thrust() const { return learned_hover_; }

    double update(
        double applied_vertical_thrust,
        double vz,
        double az,
        double roll,
        double pitch,
        double z,
        double dt,
        bool enabled = true)
    {
        if (!enabled || dt <= 0.0 || dt > 0.5) {
            return learned_hover_;
        }
        // 僅在空中準穩態懸停條件下更新估測值
        if (z > 0.40 &&
            std::abs(vz) < 0.15 &&
            std::abs(az) < 0.50 &&
            std::abs(roll) < 0.18 &&
            std::abs(pitch) < 0.18)
        {
            double alpha = dt / (tau_ + dt);
            // 由當前垂直分力與殘餘垂直加速度推算等效懸停重力推力
            double mass_est = nominal_hover_ / 9.80665;
            double instant_hover_est = applied_vertical_thrust - (mass_est * az);
            double min_bound = nominal_hover_ * 0.75;
            double max_bound = nominal_hover_ * 1.35;
            instant_hover_est = std::clamp(instant_hover_est, min_bound, max_bound);
            learned_hover_ += alpha * (instant_hover_est - learned_hover_);
            learned_hover_ = std::clamp(learned_hover_, min_bound, max_bound);
        }
        return learned_hover_;
    }

private:
    double nominal_hover_ = 6.86;
    double learned_hover_ = 6.86;
    double tau_ = 4.0;
};

/**
 * @brief ArduPilot AP_MotorsMatrix 四軸混控與「姿態優先於偏航 (Roll/Pitch Priority over Yaw)」解飽和演算法
 * 
 * 傳統混控同時對 Roll/Pitch/Yaw 縮放；ArduPilot 工業級混控會：
 * 1. 先保證基礎懸停推力與 Roll/Pitch 姿態穩定力矩。
 * 2. 若加上 Yaw 力矩會導致任一馬達觸及 MOT_SPIN_MIN 或上限，優先裁減 Yaw 力矩！
 *    徹底杜絕無人機在大角度轉彎或強偏航時因馬達飽和而失控翻滾。
 */
class AP_MotorsMatrix {
public:
    struct MotorOutputs {
        std::array<double, 4> thrust_newtons;
        bool limit_roll_pitch;
        bool limit_yaw;
        bool limit_throttle;
    };

    static MotorOutputs output_armed_stabilizing(
        double total_thrust_n,
        double tau_roll,
        double tau_pitch,
        double tau_yaw,
        double max_single_motor_thrust = 4.0,
        double mot_spin_min = 0.05,
        double throttle_headroom_ratio = 0.85)
    {
        MotorOutputs out{};
        out.limit_roll_pitch = false;
        out.limit_yaw = false;
        out.limit_throttle = false;

        double base_thrust = total_thrust_n / 4.0;
        if (base_thrust <= 0.001) {
            out.thrust_newtons = {0.0, 0.0, 0.0, 0.0};
            return out;
        }

        // 限制基礎推力保留餘裕給姿態控制 (預設保留 15% Throttle Headroom)
        double clamped_headroom = std::clamp(throttle_headroom_ratio, 0.50, 0.95);
        double max_base = max_single_motor_thrust * clamped_headroom;
        if (base_thrust > max_base) {
            base_thrust = max_base;
            out.limit_throttle = true;
        }

        // 步驟 1：先注入 Roll 與 Pitch 差動推力 (Quad-X 構型)
        // rotor_0: 前左 (+x, +y) CCW
        // rotor_1: 後左 (-x, +y) CW
        // rotor_2: 後右 (-x, -y) CCW
        // rotor_3: 前右 (+x, -y) CW
        std::array<double, 4> rp_diff = {
             tau_roll - tau_pitch,
             tau_roll + tau_pitch,
            -tau_roll + tau_pitch,
            -tau_roll - tau_pitch
        };

        double min_rp = *std::min_element(rp_diff.begin(), rp_diff.end());
        double max_rp = *std::max_element(rp_diff.begin(), rp_diff.end());

        double rp_scale = 1.0;
        if (base_thrust + min_rp < mot_spin_min) {
            double avail_down = std::max(0.0, base_thrust - mot_spin_min);
            rp_scale = std::min(rp_scale, avail_down / (-min_rp + 1e-6));
            out.limit_roll_pitch = true;
        }
        if (base_thrust + max_rp > max_single_motor_thrust) {
            double avail_up = std::max(0.0, max_single_motor_thrust - base_thrust);
            rp_scale = std::min(rp_scale, avail_up / (max_rp + 1e-6));
            out.limit_roll_pitch = true;
        }
        rp_scale = std::clamp(rp_scale, 0.0, 1.0);

        std::array<double, 4> motor_rp{};
        for (int i = 0; i < 4; ++i) {
            motor_rp[i] = base_thrust + rp_diff[i] * rp_scale;
        }

        // 步驟 2：在剩餘的馬達推力空間內，注入 Yaw 反扭矩 (Yaw Priority Secondary)
        std::array<double, 4> yaw_sign = { +1.0, -1.0, +1.0, -1.0 };
        double yaw_allowed = std::abs(tau_yaw);

        for (int i = 0; i < 4; ++i) {
            double signed_yaw = yaw_sign[i] * tau_yaw;
            if (signed_yaw < 0.0) {
                // 馬達推力向下減小，最多只能減到 mot_spin_min (MOT_SPIN_MIN 保底怠速，防止停槳鎖死)
                double room_down = std::max(0.0, motor_rp[i] - mot_spin_min);
                if (-signed_yaw > room_down) {
                    yaw_allowed = std::min(yaw_allowed, room_down);
                    out.limit_yaw = true;
                }
            } else if (signed_yaw > 0.0) {
                // 馬達推力向上增加，最多只能加到單顆馬達上限
                double room_up = std::max(0.0, max_single_motor_thrust - motor_rp[i]);
                if (signed_yaw > room_up) {
                    yaw_allowed = std::min(yaw_allowed, room_up);
                    out.limit_yaw = true;
                }
            }
        }

        double final_tau_yaw = std::copysign(yaw_allowed, tau_yaw);
        for (int i = 0; i < 4; ++i) {
            out.thrust_newtons[i] = std::clamp(
                motor_rp[i] + yaw_sign[i] * final_tau_yaw,
                mot_spin_min,
                max_single_motor_thrust
            );
        }

        return out;
    }
};

}  // namespace ardupilot_core

#endif  // ARDUPILOT_DRONE_CORE__AC_ATTITUDE_CONTROL_HPP_

