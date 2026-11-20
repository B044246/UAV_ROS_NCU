#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <cmath>
#include <algorithm>
#include <vector>

#include "ardupilot_drone_core/ac_attitude_control.hpp"

using std::placeholders::_1;

/**
 * @brief ArduPilot (ArduCopter) 工業級雙閉環串級姿態與角速度控制器節點 (Round 2 深度強化版)
 * 
 * 架構遵循 ArduPilot 官方 AC_AttitudeControl_Multi 與 AP_MotorsMatrix：
 * 1. 五態馬達軟啟動與安全狀態機 (AP_Motors::SpoolState):
 *    SHUT_DOWN -> SPIN_WHEN_ARMED -> SPOOLING_UP -> THROTTLE_UNLIMITED -> SPOOLING_DOWN，
 *    支援 `/ardupilot/cmd_arm` 緊急上鎖斷電、怠速保護 (`MOT_SPIN_ARM` / `MOT_SPIN_MIN`) 與 `/ardupilot/spool_state` 遙測。
 * 2. 外環 (Angle Loop): 採用 AP_Math::sqrt_controller 平方根非線性比例控制，
 *    限制最大角加速度 (ATC_ACCEL_R/P_MAX)，將姿態誤差轉化為目標機體角速度 (Target Body Rates)，
 *    並提取目標角加速度前饋量 (Target Angular Acceleration Feedforward)。
 * 3. 內環 (Angular Rate Loop): 採用高頻 (200Hz) AC_PID 控制器，
 *    具備誤差項 PT1 濾波 (FLTE)、微分項 PT1 低通濾波器 (FLTD)、角加速度前饋 (ATC_RAT_RLL/PIT_AFF)
 *    與雙向抗積分飽和 (Conditional I-term Clamping)。
 * 4. 線上自適應懸停推力學習器 (HoverThrustLearner):
 *    於空中準穩態懸停時自動估測真實懸停推力並發布至 `/ardupilot/learned_hover_thrust`。
 * 5. 混控分配層 (AP_MotorsMatrix): 實作「姿態優先於偏航 (Roll/Pitch Priority over Yaw)」
 *    動態解飽和演算法，並將飽和旗標閉環回傳至下個週期的 PID 積分器。
 * 6. 支援 ROS 2 線上動態調參 (Dynamic Parameter Reconfiguration)。
 */
class ArduPilotFlightController : public rclcpp::Node {
public:
    ArduPilotFlightController() : Node("ardupilot_flight_controller") {
        // 宣告並讀取 ArduCopter 標準參數
        this->declare_parameter("ATC_ANG_RLL_P", 4.5);
        this->declare_parameter("ATC_ANG_PIT_P", 4.5);
        this->declare_parameter("ATC_ANG_YAW_P", 4.5);
        this->declare_parameter("ATC_ACCEL_R_MAX", 18.0);
        this->declare_parameter("ATC_ACCEL_P_MAX", 18.0);
        this->declare_parameter("ATC_ACCEL_Y_MAX", 6.0);

        this->declare_parameter("ATC_RAT_RLL_P", 0.45);
        this->declare_parameter("ATC_RAT_RLL_I", 0.15);
        this->declare_parameter("ATC_RAT_RLL_D", 0.015);
        this->declare_parameter("ATC_RAT_RLL_IMAX", 0.40);
        this->declare_parameter("ATC_RAT_RLL_FLTD", 20.0);
        this->declare_parameter("ATC_RAT_RLL_AFF", 0.008);

        this->declare_parameter("ATC_RAT_PIT_P", 0.45);
        this->declare_parameter("ATC_RAT_PIT_I", 0.15);
        this->declare_parameter("ATC_RAT_PIT_D", 0.015);
        this->declare_parameter("ATC_RAT_PIT_IMAX", 0.40);
        this->declare_parameter("ATC_RAT_PIT_FLTD", 20.0);
        this->declare_parameter("ATC_RAT_PIT_AFF", 0.008);

        this->declare_parameter("ATC_RAT_YAW_P", 0.65);
        this->declare_parameter("ATC_RAT_YAW_I", 0.08);
        this->declare_parameter("ATC_RAT_YAW_D", 0.00);
        this->declare_parameter("ATC_RAT_YAW_IMAX", 0.25);
        this->declare_parameter("ATC_RAT_YAW_FLTE", 5.0);

        this->declare_parameter("MOT_THST_HOVER", 6.86);
        this->declare_parameter("MOT_HOVER_LEARN", true);
        this->declare_parameter("MOT_MAX_THRUST", 4.0);
        this->declare_parameter("MOT_YAW_HEADROOM", 0.25);
        this->declare_parameter("MOT_THST_HEADROOM", 0.85);
        this->declare_parameter("MOT_SPIN_MIN", 0.05);
        this->declare_parameter("MOT_SPIN_ARM", 0.03);
        this->declare_parameter("MOT_SPOOL_TIME", 0.40);
        this->declare_parameter("MOT_SLEW_ALPHA", 0.40);
        this->declare_parameter("AUTO_ARM_ON_START", true);

        load_parameters();

        // 註冊線上動態調參回呼函式 (支援 ros2 param set 即時更新 PID 增益)
        param_cb_handle_ = this->add_on_set_parameters_callback(
            std::bind(&ArduPilotFlightController::on_parameter_change, this, _1));

        // 1. 訂閱上層任務規劃器 (mission_planner) 或 MAVROS 姿態目標指令
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_attitude", 10, std::bind(&ArduPilotFlightController::cmd_callback, this, _1));

        mavros_att_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/mavros/setpoint_raw/target_attitude", 10, std::bind(&ArduPilotFlightController::cmd_callback, this, _1));

        // 2. 訂閱安全解鎖/上鎖指令 (/ardupilot/cmd_arm)
        arm_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/ardupilot/cmd_arm", 10, std::bind(&ArduPilotFlightController::arm_callback, this, _1));

        // 3. 訂閱里程計狀態估測 (/odom)
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&ArduPilotFlightController::odom_callback, this, _1));

        // 4. 發布 4 軸推進器推力指令至 motor_bridge / Gazebo
        motor_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/velocity_controller/commands", 10);

        // 5. 發布 ArduPilot 內環目標角速度供除錯與儀表板監控
        rate_target_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
            "/ardupilot/target_body_rates", 10);

        // 6. 發布混控飽和旗標與 PID 積分器狀態供診斷監控
        saturation_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/ardupilot/saturation_flags", 10);

        // 7. 發布安全解鎖狀態與五態 SpoolState 狀態
        armed_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            "/ardupilot/armed_state", 10);
        spool_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/ardupilot/spool_state", 10);
        hover_learn_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "/ardupilot/learned_hover_thrust", 10);

        // 8. 發布相容 MAVROS 的本地位置里程計
        mavros_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "/mavros/local_position/odom", 10);

        // 啟動 200Hz (5ms) 工業級飛控內環定時器
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5), std::bind(&ArduPilotFlightController::control_loop, this));

        RCLCPP_INFO(
            this->get_logger(),
            "✅ [ArduCopter SITL Core] AC_AttitudeControl_Multi + AP_MotorsMatrix + SpoolState 已啟動！(200Hz 雙閉環 | Armed=%s)",
            is_armed_ ? "TRUE" : "FALSE"
        );
    }

private:
    double dt_ = 0.005; // 200Hz (5ms)

    // ArduCopter 外環與混控參數
    double ang_rll_p_ = 4.5;
    double ang_pit_p_ = 4.5;
    double ang_yaw_p_ = 4.5;
    double accel_r_max_ = 18.0;
    double accel_p_max_ = 18.0;
    double accel_y_max_ = 6.0;

    // ArduCopter 內環參數緩存 (供線上動態調參即時生效)
    double rat_rll_p_ = 0.45, rat_rll_i_ = 0.15, rat_rll_d_ = 0.015, rat_rll_imax_ = 0.40, rat_rll_fltd_ = 20.0, rat_rll_aff_ = 0.008;
    double rat_pit_p_ = 0.45, rat_pit_i_ = 0.15, rat_pit_d_ = 0.015, rat_pit_imax_ = 0.40, rat_pit_fltd_ = 20.0, rat_pit_aff_ = 0.008;
    double rat_yaw_p_ = 0.65, rat_yaw_i_ = 0.08, rat_yaw_d_ = 0.000, rat_yaw_imax_ = 0.25, rat_yaw_flte_ = 5.0;

    double hover_thrust_ = 6.86;
    bool hover_learn_enabled_ = true;
    double max_single_motor_thrust_ = 4.0;
    double mot_yaw_headroom_ = 0.25;
    double throttle_headroom_ratio_ = 0.85;
    double mot_spin_min_ = 0.05;
    double mot_spin_arm_ = 0.03;
    double mot_spool_time_ = 0.40;
    double motor_slew_alpha_ = 0.40;
    bool is_armed_ = true;

    // ArduCopter 內環 AC_PID、SpoolStateMachine 與 HoverThrustLearner 實例
    ardupilot_core::AC_PID pid_rate_roll_;
    ardupilot_core::AC_PID pid_rate_pitch_;
    ardupilot_core::AC_PID pid_rate_yaw_;
    ardupilot_core::AP_SpoolStateMachine spool_sm_{0.40, 0.25};
    ardupilot_core::HoverThrustLearner hover_learner_{6.86, 4.0};

    // 目標姿態與總推力
    double target_thrust_ = 0.0;
    double target_roll_ = 0.0;
    double target_pitch_ = 0.0;
    double target_yaw_rate_ = 0.0;
    double prev_target_roll_rate_ = 0.0;
    double prev_target_pitch_rate_ = 0.0;
    double target_roll_accel_filt_ = 0.0;
    double target_pitch_accel_filt_ = 0.0;

    // 當前機體姿態、角速度与垂直狀態
    double current_z_ = 0.0;
    double current_vz_ = 0.0;
    double prev_vz_ = 0.0;
    double current_az_ = 0.0;
    double current_roll_ = 0.0;
    double current_pitch_ = 0.0;
    double current_yaw_ = 0.0;
    double current_roll_rate_ = 0.0;
    double current_pitch_rate_ = 0.0;
    double current_yaw_rate_ = 0.0;

    // 電調轉子平滑狀態
    std::array<double, 4> motor_filtered_{0.0, 0.0, 0.0, 0.0};

    // 混控飽和閉環記憶狀態 (Industrial Anti-Windup Saturation Feedback)
    bool limit_roll_pitch_prev_ = false;
    bool limit_yaw_prev_ = false;
    bool limit_throttle_prev_ = false;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr mavros_att_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rate_target_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr saturation_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr armed_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr spool_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr hover_learn_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr mavros_odom_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    void apply_pid_gains() {
        pid_rate_roll_.set_gains(rat_rll_p_, rat_rll_i_, rat_rll_d_, rat_rll_imax_, rat_rll_fltd_, 0.0);
        pid_rate_pitch_.set_gains(rat_pit_p_, rat_pit_i_, rat_pit_d_, rat_pit_imax_, rat_pit_fltd_, 0.0);
        // Yaw 軸採用 FLTE (誤差項 PT1 低通濾波，第 6 個參數) 抑制偏航角速度高頻噪聲
        pid_rate_yaw_.set_gains(rat_yaw_p_, rat_yaw_i_, rat_yaw_d_, rat_yaw_imax_, 20.0, rat_yaw_flte_);
        spool_sm_.set_times(mot_spool_time_, 0.25);
    }

    void load_parameters() {
        ang_rll_p_ = this->get_parameter("ATC_ANG_RLL_P").as_double();
        ang_pit_p_ = this->get_parameter("ATC_ANG_PIT_P").as_double();
        ang_yaw_p_ = this->get_parameter("ATC_ANG_YAW_P").as_double();
        accel_r_max_ = this->get_parameter("ATC_ACCEL_R_MAX").as_double();
        accel_p_max_ = this->get_parameter("ATC_ACCEL_P_MAX").as_double();
        accel_y_max_ = this->get_parameter("ATC_ACCEL_Y_MAX").as_double();

        rat_rll_p_ = this->get_parameter("ATC_RAT_RLL_P").as_double();
        rat_rll_i_ = this->get_parameter("ATC_RAT_RLL_I").as_double();
        rat_rll_d_ = this->get_parameter("ATC_RAT_RLL_D").as_double();
        rat_rll_imax_ = this->get_parameter("ATC_RAT_RLL_IMAX").as_double();
        rat_rll_fltd_ = this->get_parameter("ATC_RAT_RLL_FLTD").as_double();
        rat_rll_aff_ = this->get_parameter("ATC_RAT_RLL_AFF").as_double();

        rat_pit_p_ = this->get_parameter("ATC_RAT_PIT_P").as_double();
        rat_pit_i_ = this->get_parameter("ATC_RAT_PIT_I").as_double();
        rat_pit_d_ = this->get_parameter("ATC_RAT_PIT_D").as_double();
        rat_pit_imax_ = this->get_parameter("ATC_RAT_PIT_IMAX").as_double();
        rat_pit_fltd_ = this->get_parameter("ATC_RAT_PIT_FLTD").as_double();
        rat_pit_aff_ = this->get_parameter("ATC_RAT_PIT_AFF").as_double();

        rat_yaw_p_ = this->get_parameter("ATC_RAT_YAW_P").as_double();
        rat_yaw_i_ = this->get_parameter("ATC_RAT_YAW_I").as_double();
        rat_yaw_d_ = this->get_parameter("ATC_RAT_YAW_D").as_double();
        rat_yaw_imax_ = this->get_parameter("ATC_RAT_YAW_IMAX").as_double();
        rat_yaw_flte_ = this->get_parameter("ATC_RAT_YAW_FLTE").as_double();

        hover_thrust_ = std::max(0.2, this->get_parameter("MOT_THST_HOVER").as_double());
        hover_learn_enabled_ = this->get_parameter("MOT_HOVER_LEARN").as_bool();
        max_single_motor_thrust_ = this->get_parameter("MOT_MAX_THRUST").as_double();
        mot_yaw_headroom_ = this->get_parameter("MOT_YAW_HEADROOM").as_double();
        throttle_headroom_ratio_ = this->get_parameter("MOT_THST_HEADROOM").as_double();
        mot_spin_min_ = this->get_parameter("MOT_SPIN_MIN").as_double();
        mot_spin_arm_ = this->get_parameter("MOT_SPIN_ARM").as_double();
        mot_spool_time_ = this->get_parameter("MOT_SPOOL_TIME").as_double();
        motor_slew_alpha_ = this->get_parameter("MOT_SLEW_ALPHA").as_double();
        is_armed_ = this->get_parameter("AUTO_ARM_ON_START").as_bool();

        hover_learner_.reset(hover_thrust_);
        apply_pid_gains();
    }

    rcl_interfaces::msg::SetParametersResult on_parameter_change(
        const std::vector<rclcpp::Parameter> & parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "Parameters updated dynamically";

        for (const auto & param : parameters) {
            const auto & name = param.get_name();
            if (name == "ATC_ANG_RLL_P") ang_rll_p_ = param.as_double();
            else if (name == "ATC_ANG_PIT_P") ang_pit_p_ = param.as_double();
            else if (name == "ATC_ANG_YAW_P") ang_yaw_p_ = param.as_double();
            else if (name == "ATC_ACCEL_R_MAX") accel_r_max_ = param.as_double();
            else if (name == "ATC_ACCEL_P_MAX") accel_p_max_ = param.as_double();
            else if (name == "ATC_ACCEL_Y_MAX") accel_y_max_ = param.as_double();
            else if (name == "ATC_RAT_RLL_P") rat_rll_p_ = param.as_double();
            else if (name == "ATC_RAT_RLL_I") rat_rll_i_ = param.as_double();
            else if (name == "ATC_RAT_RLL_D") rat_rll_d_ = param.as_double();
            else if (name == "ATC_RAT_RLL_IMAX") rat_rll_imax_ = param.as_double();
            else if (name == "ATC_RAT_RLL_FLTD") rat_rll_fltd_ = param.as_double();
            else if (name == "ATC_RAT_RLL_AFF") rat_rll_aff_ = param.as_double();
            else if (name == "ATC_RAT_PIT_P") rat_pit_p_ = param.as_double();
            else if (name == "ATC_RAT_PIT_I") rat_pit_i_ = param.as_double();
            else if (name == "ATC_RAT_PIT_D") rat_pit_d_ = param.as_double();
            else if (name == "ATC_RAT_PIT_IMAX") rat_pit_imax_ = param.as_double();
            else if (name == "ATC_RAT_PIT_FLTD") rat_pit_fltd_ = param.as_double();
            else if (name == "ATC_RAT_PIT_AFF") rat_pit_aff_ = param.as_double();
            else if (name == "ATC_RAT_YAW_P") rat_yaw_p_ = param.as_double();
            else if (name == "ATC_RAT_YAW_I") rat_yaw_i_ = param.as_double();
            else if (name == "ATC_RAT_YAW_D") rat_yaw_d_ = param.as_double();
            else if (name == "ATC_RAT_YAW_IMAX") rat_yaw_imax_ = param.as_double();
            else if (name == "ATC_RAT_YAW_FLTE") rat_yaw_flte_ = param.as_double();
            else if (name == "MOT_THST_HOVER") {
                hover_thrust_ = std::max(0.2, param.as_double());
                hover_learner_.reset(hover_thrust_);
            }
            else if (name == "MOT_HOVER_LEARN") hover_learn_enabled_ = param.as_bool();
            else if (name == "MOT_MAX_THRUST") max_single_motor_thrust_ = param.as_double();
            else if (name == "MOT_YAW_HEADROOM") mot_yaw_headroom_ = param.as_double();
            else if (name == "MOT_THST_HEADROOM") throttle_headroom_ratio_ = param.as_double();
            else if (name == "MOT_SPIN_MIN") mot_spin_min_ = param.as_double();
            else if (name == "MOT_SPIN_ARM") mot_spin_arm_ = param.as_double();
            else if (name == "MOT_SPOOL_TIME") mot_spool_time_ = param.as_double();
            else if (name == "MOT_SLEW_ALPHA") motor_slew_alpha_ = param.as_double();
            else if (name == "AUTO_ARM_ON_START") is_armed_ = param.as_bool();
        }

        apply_pid_gains();
        RCLCPP_INFO(this->get_logger(), "🔄 [Dynamic Reconfigure] 飛控控制參數已即時更新！");
        return result;
    }

public:
    bool is_armed() const { return is_armed_; }
    ardupilot_core::MotorSpoolState get_spool_state() const { return spool_sm_.get_state(); }
    double get_learned_hover_thrust() const { return hover_learner_.get_learned_hover_thrust(); }
    std::array<double, 4> get_motor_filtered() const { return motor_filtered_; }
    bool get_limit_roll_pitch() const { return limit_roll_pitch_prev_; }
    bool get_limit_yaw() const { return limit_yaw_prev_; }
    double get_rat_rll_p() const { return rat_rll_p_; }

    void arm_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (is_armed_ != msg->data) {
            is_armed_ = msg->data;
            pid_rate_roll_.reset();
            pid_rate_pitch_.reset();
            pid_rate_yaw_.reset();
            prev_target_roll_rate_ = 0.0;
            prev_target_pitch_rate_ = 0.0;
            target_roll_accel_filt_ = 0.0;
            target_pitch_accel_filt_ = 0.0;
            limit_roll_pitch_prev_ = false;
            limit_yaw_prev_ = false;
            limit_throttle_prev_ = false;
            if (!is_armed_) {
                spool_sm_.reset();
                motor_filtered_ = {0.0, 0.0, 0.0, 0.0};
            }
            RCLCPP_WARN(
                this->get_logger(),
                "⚡ 飛控馬達安全狀態切換: %s",
                is_armed_ ? "已解鎖 (ARMED)" : "已上鎖斷電 (DISARMED)"
            );
        }
    }

    void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        target_thrust_ = msg->linear.z;
        target_roll_ = msg->angular.x;
        target_pitch_ = msg->angular.y;
        target_yaw_rate_ = msg->angular.z;
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_z_ = msg->pose.pose.position.z;
        double raw_vz = msg->twist.twist.linear.z;
        current_az_ = 0.3 * ((raw_vz - prev_vz_) / 0.02) + 0.7 * current_az_;
        prev_vz_ = raw_vz;
        current_vz_ = raw_vz;

        const auto & q = msg->pose.pose.orientation;
        double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        current_roll_ = std::atan2(sinr_cosp, cosr_cosp);

        double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        current_pitch_ = (std::abs(sinp) >= 1.0) ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);

        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

        // 陀螺儀角速度低通濾波 (模擬 ArduPilot INS_GYRO_FILTER)
        const double gyro_alpha = 0.45;
        current_roll_rate_ = gyro_alpha * msg->twist.twist.angular.x + (1.0 - gyro_alpha) * current_roll_rate_;
        current_pitch_rate_ = gyro_alpha * msg->twist.twist.angular.y + (1.0 - gyro_alpha) * current_pitch_rate_;
        current_yaw_rate_ = gyro_alpha * msg->twist.twist.angular.z + (1.0 - gyro_alpha) * current_yaw_rate_;

        // 同步轉發至 MAVROS 標準里程計 Topic
        mavros_odom_pub_->publish(*msg);
    }

    void control_loop() {
        std_msgs::msg::Bool armed_msg;
        armed_msg.data = is_armed_;
        armed_pub_->publish(armed_msg);

        bool throttle_requested = (target_thrust_ > 0.05);
        auto spool_state = spool_sm_.update(is_armed_, throttle_requested, dt_);

        std_msgs::msg::String spool_msg;
        spool_msg.data = ardupilot_core::spool_state_to_string(spool_state);
        spool_pub_->publish(spool_msg);

        // 未解鎖或無飛行推力請求狀態（SHUT_DOWN / SPIN_WHEN_ARMED / SPOOLING_DOWN）：重置 PID 積分器
        if (!is_armed_ || !throttle_requested || spool_state == ardupilot_core::MotorSpoolState::SHUT_DOWN) {
            pid_rate_roll_.reset();
            pid_rate_pitch_.reset();
            pid_rate_yaw_.reset();
            prev_target_roll_rate_ = 0.0;
            prev_target_pitch_rate_ = 0.0;
            target_roll_accel_filt_ = 0.0;
            target_pitch_accel_filt_ = 0.0;
            limit_roll_pitch_prev_ = false;
            limit_yaw_prev_ = false;
            limit_throttle_prev_ = false;

            double idle_thrust = 0.0;
            if (is_armed_ && spool_state == ardupilot_core::MotorSpoolState::SPIN_WHEN_ARMED) {
                idle_thrust = mot_spin_arm_;
                motor_filtered_ = {idle_thrust, idle_thrust, idle_thrust, idle_thrust};
            } else if (is_armed_ && spool_state == ardupilot_core::MotorSpoolState::SPOOLING_DOWN) {
                double p = spool_sm_.get_progress();
                for (size_t i = 0; i < 4; ++i) {
                    motor_filtered_[i] = std::max(mot_spin_arm_, mot_spin_arm_ + p * (motor_filtered_[i] - mot_spin_arm_));
                }
            } else {
                motor_filtered_ = {0.0, 0.0, 0.0, 0.0};
            }

            geometry_msgs::msg::Vector3 zero_rate_msg;
            rate_target_pub_->publish(zero_rate_msg);

            std_msgs::msg::Float64MultiArray sat_msg;
            sat_msg.data = {
                0.0, 0.0, 0.0,
                is_armed_ ? 1.0 : 0.0,
                0.0, 0.0, 0.0,
                static_cast<double>(spool_state),
                hover_learner_.get_learned_hover_thrust()
            };
            saturation_pub_->publish(sat_msg);

            std_msgs::msg::Float64 hover_msg;
            hover_msg.data = hover_learner_.get_learned_hover_thrust();
            hover_learn_pub_->publish(hover_msg);

            std_msgs::msg::Float64MultiArray idle_msg;
            idle_msg.data = {motor_filtered_[0], motor_filtered_[1], motor_filtered_[2], motor_filtered_[3]};
            motor_pub_->publish(idle_msg);
            return;
        }

        // 地面起飛保護：當總推力尚處於地面階段 (< 50% 標稱懸停推力) 或馬達正處於軟啟動時，鎖住積分器防止地面摩擦累積 I-term
        bool limit_integrator = (target_thrust_ < 0.5 * hover_thrust_) || (spool_state != ardupilot_core::MotorSpoolState::THROTTLE_UNLIMITED);
        bool limit_roll_pitch_integrator = limit_integrator || limit_roll_pitch_prev_;
        bool limit_yaw_integrator = limit_integrator || limit_yaw_prev_;

        // =================================================================
        // 1. 外環姿態控制 (AC_AttitudeControl::attitude_controller_run_quat)
        //    使用 sqrt_controller 計算目標機體角速度 (rad/s) 與目標角加速度前饋
        // =================================================================
        double err_roll = target_roll_ - current_roll_;
        double err_pitch = target_pitch_ - current_pitch_;

        double target_roll_rate = ardupilot_core::sqrt_controller(
            err_roll, ang_rll_p_, accel_r_max_, dt_);
        double target_pitch_rate = ardupilot_core::sqrt_controller(
            err_pitch, ang_pit_p_, accel_p_max_, dt_);

        // 計算目標角加速度前饋 (Target Angular Acceleration Feedforward) 並限制於 ATC_ACCEL_MAX
        double raw_roll_accel = std::clamp(
            (target_roll_rate - prev_target_roll_rate_) / dt_, -accel_r_max_, accel_r_max_);
        double raw_pitch_accel = std::clamp(
            (target_pitch_rate - prev_target_pitch_rate_) / dt_, -accel_p_max_, accel_p_max_);
        prev_target_roll_rate_ = target_roll_rate;
        prev_target_pitch_rate_ = target_pitch_rate;

        target_roll_accel_filt_ = 0.35 * raw_roll_accel + 0.65 * target_roll_accel_filt_;
        target_pitch_accel_filt_ = 0.35 * raw_pitch_accel + 0.65 * target_pitch_accel_filt_;

        // 發布目標角速度供監控
        geometry_msgs::msg::Vector3 rate_msg;
        rate_msg.x = target_roll_rate;
        rate_msg.y = target_pitch_rate;
        rate_msg.z = target_yaw_rate_;
        rate_target_pub_->publish(rate_msg);

        // =================================================================
        // 2. 內環角速度 PID 控制 + 角加速度前饋 (AC_AttitudeControl_Multi::rate_controller_run)
        // =================================================================
        double tau_roll = std::clamp(
            pid_rate_roll_.update_with_accel_ff(
                target_roll_rate, current_roll_rate_, dt_, limit_roll_pitch_integrator,
                target_roll_accel_filt_, rat_rll_aff_),
            -1.5, 1.5
        );
        double tau_pitch = std::clamp(
            pid_rate_pitch_.update_with_accel_ff(
                target_pitch_rate, current_pitch_rate_, dt_, limit_roll_pitch_integrator,
                target_pitch_accel_filt_, rat_pit_aff_),
            -1.5, 1.5
        );
        double tau_yaw = std::clamp(
            pid_rate_yaw_.update_all(target_yaw_rate_, current_yaw_rate_, dt_, limit_yaw_integrator),
            -0.8, 0.8
        );

        // =================================================================
        // 3. 線上自適應懸停推力估測與混控補償
        // =================================================================
        double current_total_motor = motor_filtered_[0] + motor_filtered_[1] + motor_filtered_[2] + motor_filtered_[3];
        double vertical_thrust_applied = current_total_motor * std::cos(current_roll_) * std::cos(current_pitch_);
        double learned_hover = hover_learner_.update(
            vertical_thrust_applied, current_vz_, current_az_,
            current_roll_, current_pitch_, current_z_, dt_, hover_learn_enabled_);

        std_msgs::msg::Float64 hover_msg;
        hover_msg.data = learned_hover;
        hover_learn_pub_->publish(hover_msg);

        // =================================================================
        // 4. 電機混控與姿態優先解飽和 (AP_MotorsMatrix::output_armed_stabilizing)
        // =================================================================
        auto mix_out = ardupilot_core::AP_MotorsMatrix::output_armed_stabilizing(
            target_thrust_,
            tau_roll,
            tau_pitch,
            tau_yaw,
            max_single_motor_thrust_,
            mot_spin_min_,
            throttle_headroom_ratio_
        );

        // 儲存當前馬達混控飽和狀態，閉環回傳給下一個控制週期 (5ms 後) 的 PID 積分器
        limit_roll_pitch_prev_ = mix_out.limit_roll_pitch;
        limit_yaw_prev_ = mix_out.limit_yaw;
        limit_throttle_prev_ = mix_out.limit_throttle;

        // 發布飽和旗標、積分器、Spool 狀態與學習懸停推力供診斷監控
        std_msgs::msg::Float64MultiArray sat_msg;
        sat_msg.data = {
            mix_out.limit_roll_pitch ? 1.0 : 0.0,
            mix_out.limit_yaw ? 1.0 : 0.0,
            mix_out.limit_throttle ? 1.0 : 0.0,
            is_armed_ ? 1.0 : 0.0,
            pid_rate_roll_.get_integrator(),
            pid_rate_pitch_.get_integrator(),
            pid_rate_yaw_.get_integrator(),
            static_cast<double>(spool_state),
            learned_hover
        };
        saturation_pub_->publish(sat_msg);

        // =================================================================
        // 5. 電調與旋翼動態平滑輸出 (整合 Spool 軟啟動包絡線)
        // =================================================================
        double spool_env = (spool_state == ardupilot_core::MotorSpoolState::THROTTLE_UNLIMITED)
            ? 1.0
            : std::clamp(0.35 + 0.65 * spool_sm_.get_progress(), 0.35, 1.0);

        std_msgs::msg::Float64MultiArray cmd_msg;
        cmd_msg.data.resize(4);
        for (size_t i = 0; i < 4; ++i) {
            double spooled_target = mix_out.thrust_newtons[i] * spool_env;
            motor_filtered_[i] = motor_slew_alpha_ * spooled_target
                               + (1.0 - motor_slew_alpha_) * motor_filtered_[i];
            cmd_msg.data[i] = std::max(mot_spin_min_, motor_filtered_[i]);
        }

        motor_pub_->publish(cmd_msg);
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArduPilotFlightController>());
    rclcpp::shutdown();
    return 0;
}

