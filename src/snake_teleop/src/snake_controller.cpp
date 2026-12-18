#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <kdl/chain.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <urdf/model.h>

#include "snake_teleop/stair_gait.hpp"

using namespace std::chrono_literals;

class SnakeController : public rclcpp::Node {
public:
  SnakeController()
  : Node("snake_controller"), initialized_(false)
  {
    stick_deadzone_ = std::clamp(
        this->declare_parameter<double>("stick_deadzone", 0.1), 0.0, 0.95);
    trigger_deadzone_ = std::clamp(
        this->declare_parameter<double>("trigger_deadzone", 0.05), 0.0, 0.95);
    joy_timeout_sec_ =
      std::max(this->declare_parameter<double>("joy_timeout", 0.25), 0.05);
    max_wheel_speed_ =
      std::max(this->declare_parameter<double>("max_wheel_speed", 7.5), 0.0);
    wheel_command_sign_ = this->declare_parameter<double>("wheel_command_sign", 1.0) < 0.0 ?
      -1.0 : 1.0;
    max_steer_angle_rad_ = std::clamp(
        this->declare_parameter<double>("max_steer_angle", 0.5235987756), 0.0,
        1.5708);
    lift_rate_rad_s_ =
      std::max(this->declare_parameter<double>("lift_rate", 1.0), 0.0);
    control_lift_ = this->declare_parameter<bool>("control_lift", true);
    motor_enabled_ = !this->declare_parameter<bool>("require_motor_enable", false);
    joint_state_topic_ = this->declare_parameter<std::string>(
        "stair_joint_state_topic", "/joint_states_sim");

    snake_teleop::StairGaitParameters stair_parameters;
    stair_parameters.wheel_speed_rad_s = std::max(
        this->declare_parameter<double>("stair_wheel_speed", 3.0), 0.1);
    stair_parameters.wheel_radius_m = std::max(
        this->declare_parameter<double>("stair_wheel_radius", 0.060), 0.001);
    stair_parameters.module_pitch_m = std::max(
        this->declare_parameter<double>("stair_module_pitch", 0.325), 0.05);
    stair_parameters.nominal_drive_efficiency = std::clamp(
        this->declare_parameter<double>("stair_drive_efficiency", 0.75), 0.05,
        1.5);
    stair_parameters.riser_blend_m = std::max(
        this->declare_parameter<double>("stair_riser_blend", 0.320), 0.05);
    stair_parameters.max_lift_angle_rad = std::clamp(
        this->declare_parameter<double>("stair_max_lift_angle", 1.20), 0.1,
        1.5708);
    stair_parameters.max_lift_rate_rad_s = std::max(
        this->declare_parameter<double>("stair_max_lift_rate", 0.80), 0.05);
    active_lift_count_ = static_cast<size_t>(std::clamp<int64_t>(
        this->declare_parameter<int64_t>("active_lift_count", 4), 1, 4));
    lift_signs_ = this->declare_parameter<std::vector<double>>(
      "lift_joint_signs", std::vector<double>(snake_teleop::kLiftJointCount, 1.0));
    if (lift_signs_.size() != snake_teleop::kLiftJointCount) {
      throw std::invalid_argument("lift_joint_signs must contain four values");
    }
    stair_parameters.active_lift_count = active_lift_count_;
    stair_parameters.sequence_timeout_s =
      std::max(this->declare_parameter<double>("stair_timeout", 45.0), 5.0);
    stair_parameters.pause_for_joint_error_rad = std::clamp(
        this->declare_parameter<double>("stair_joint_pause_error", 0.30), 0.05,
        1.0);
    stair_gait_ = snake_teleop::StairGait(stair_parameters);
    last_timer_time_ = std::chrono::steady_clock::now();

    // --- 1. Joy購読 ---
    // Joy callbackでは状態を保存するだけにする。速度計算とpublishは
    // wall timer側で行い、イベント停止時にも必ず0指令を送れるようにする。
    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
        "/joy", 10, [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
        if (msg->axes.size() < 6 || msg->buttons.size() < 6) {
          RCLCPP_WARN(this->get_logger(),
                        "Ignoring Joy message: expected >=6 axes/buttons");
          return;
        }
        latest_joy_ = msg;
        last_joy_time_ = std::chrono::steady_clock::now();
        joy_received_ = true;
        });
    // コンストラクタ内に追加
    lift_angles_.assign(snake_teleop::kLiftJointCount, 0.0); // 最初は全部 0.0（水平）
    target_lift_idx_ = static_cast<int>(snake_teleop::kLiftJointCount - active_lift_count_);

    // --- 2. ジョイント・フレーム定義 ---
    steer_joints_ = this->declare_parameter<std::vector<std::string>>(
      "steer_joint_names", {"steer_base", "steer1", "steer3", "steer4"});
    lift_joints_ = this->declare_parameter<std::vector<std::string>>(
      "lift_joint_names", {"lift_base", "lift1", "lift3", "lift4"});
    wheel_joints_ = this->declare_parameter<std::vector<std::string>>(
      "wheel_joint_names", {"wheel_left_base", "wheel_right_base", "wheel_left1",
        "wheel_right1", "wheel_left3", "wheel_right3", "wheel_left4",
        "wheel_right4", "wheel_left_end", "wheel_right_end"});
    if (lift_joints_.size() != snake_teleop::kLiftJointCount) {
      throw std::invalid_argument("lift_joint_names must contain four joints");
    }
    target_frames_ = this->declare_parameter<std::vector<std::string>>(
      "steer_target_frames", {"sim/arm-yaw_start_1", "sim/arm-yaw1_1",
        "sim/arm-yaw3_1", "sim/arm-yaw4_1", "sim/base_end_1"});

    // robot_state_publisherのlatched topicからURDFを受け取り、一定曲率制御で
    // 使うsteer間隔と関節可動範囲をモデルそのものから一度だけ算出する。
    auto description_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    description_qos.transient_local().reliable();
    robot_description_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/robot_description", description_qos,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        load_steering_geometry(msg->data);
        });

    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        joint_state_topic_, rclcpp::SensorDataQoS(),
        std::bind(&SnakeController::joint_state_callback, this,
                  std::placeholders::_1));
    ui_lift_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states_ideal", 10,
        std::bind(&SnakeController::ui_lift_callback, this,
                  std::placeholders::_1));
    ui_manual_mode_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/snake/hardware/manual_steering_mode", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          ui_manual_steering_ = msg->data;
        });
    ui_manual_angles_sub_ =
        this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/snake/hardware/manual_steer_angles", 10,
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          if (msg->data.size() != steer_joints_.size()) {
            return;
          }
          for (size_t i = 0; i < msg->data.size(); ++i) {
            if (std::isfinite(msg->data[i])) {
              ui_steer_angles_[i] = msg->data[i];
            }
          }
        });
    ui_motor_enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/snake/hardware/enable", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          motor_enabled_ = msg->data;
          if (!motor_enabled_) {
            cancel_stair_sequence("motor power disabled from control UI");
          }
        });

    // --- 3. パブリッシャー生成 ---
    auto create_pubs = [this](const std::vector<std::string> & j,
      std::string type) {
        for (const auto & n : j) {
          pubs_[n] = this->create_publisher<std_msgs::msg::Float64>(
            "/model/snake/joint/" + n + "/" + type, 10);
        }
      };
    create_pubs(steer_joints_, "cmd_pos");
    if (control_lift_) {
      create_pubs(lift_joints_, "cmd_pos");
    }
    create_pubs(wheel_joints_, "cmd_vel");
    last_ui_lift_angles_.assign(lift_joints_.size(), std::nan(""));
    ui_steer_angles_.assign(steer_joints_.size(), 0.0);

    using Trigger = std_srvs::srv::Trigger;
    stairs_up_service_ = this->create_service<Trigger>(
        "/snake/stairs/up",
      [this](const std::shared_ptr<Trigger::Request>,
      std::shared_ptr<Trigger::Response> response) {
        response->success = start_stair_sequence(
              snake_teleop::StairDirection::Up, response->message);
        });
    stairs_down_service_ = this->create_service<Trigger>(
        "/snake/stairs/down",
      [this](const std::shared_ptr<Trigger::Request>,
      std::shared_ptr<Trigger::Response> response) {
        response->success = start_stair_sequence(
              snake_teleop::StairDirection::Down, response->message);
        });
    stairs_cancel_service_ = this->create_service<Trigger>(
        "/snake/stairs/cancel",
      [this](const std::shared_ptr<Trigger::Request>,
      std::shared_ptr<Trigger::Response> response) {
        cancel_stair_sequence("service request");
        response->success = true;
        response->message = "stair sequence cancelled; wheels stopped";
        });
    stairs_status_service_ = this->create_service<Trigger>(
        "/snake/stairs/status",
      [this](const std::shared_ptr<Trigger::Request>,
      std::shared_ptr<Trigger::Response> response) {
        response->success = !stair_gait_.has_fault();
        response->message = stair_status_message();
        });

    timer_ = this->create_wall_timer(
        33ms, std::bind(&SnakeController::timer_callback, this));
    initialized_ = true;
  }

private:
  std::array<double, snake_teleop::kLiftJointCount>
  commanded_lift_array() const
  {
    std::array<double, snake_teleop::kLiftJointCount> result{};
    for (size_t i = 0; i < result.size() && i < lift_angles_.size(); ++i) {
      result[i] = lift_angles_[i];
    }
    return result;
  }

  std::optional<std::array<double, snake_teleop::kLiftJointCount>>
  measured_lift_array() const
  {
    if (!joint_state_received_) {
      return std::nullopt;
    }
    const auto age =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      last_joint_state_time_)
      .count();
    if (age > joint_state_timeout_sec_) {
      return std::nullopt;
    }

    std::array<double, snake_teleop::kLiftJointCount> result{};
    for (size_t i = 0; i < lift_joints_.size(); ++i) {
      const auto position = measured_joint_positions_.find(lift_joints_[i]);
      if (position == measured_joint_positions_.end() ||
        !std::isfinite(position->second))
      {
        return std::nullopt;
      }
      result[i] = position->second * lift_signs_[i];
    }
    return result;
  }

  void ui_lift_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (!control_lift_ || stair_gait_.blocks_manual_control()) {
      return;
    }
    const size_t first_active = lift_joints_.size() - active_lift_count_;
    for (size_t i = first_active; i < lift_joints_.size(); ++i) {
      for (size_t j = 0; j < msg->name.size() && j < msg->position.size(); ++j) {
        if (msg->name[j] != lift_joints_[i] || !std::isfinite(msg->position[j])) {
          continue;
        }
        const double logical_angle = msg->position[j] * lift_signs_[i];
        if (!std::isfinite(last_ui_lift_angles_[i]) ||
            std::abs(logical_angle - last_ui_lift_angles_[i]) > 1e-4) {
          lift_angles_[i] = std::clamp(logical_angle, -1.2, 1.2);
          last_ui_lift_angles_[i] = logical_angle;
        }
        break;
      }
    }
  }

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::vector<double> wheel_deltas;
    wheel_deltas.reserve(wheel_joints_.size());
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      const std::string & name = msg->name[i];
      const double position = msg->position[i];
      if (!std::isfinite(position)) {
        continue;
      }
      measured_joint_positions_[name] = position;

      if (name.rfind("wheel", 0) != 0) {
        continue;
      }
      const auto previous = previous_wheel_positions_.find(name);
      if (previous != previous_wheel_positions_.end()) {
        const double joint_delta = position - previous->second;
        if (std::abs(joint_delta) <= maximum_wheel_delta_rad_) {
          const double side_sign = name.find("right") != std::string::npos ?
            -1.0 : 1.0;
          wheel_deltas.push_back(side_sign * joint_delta * wheel_command_sign_);
        }
      }
      previous_wheel_positions_[name] = position;
    }

    const auto now = std::chrono::steady_clock::now();
    joint_state_received_ = true;
    last_joint_state_time_ = now;
    if (wheel_deltas.size() < 4) {
      return;
    }

    std::sort(wheel_deltas.begin(), wheel_deltas.end());
    const size_t middle = wheel_deltas.size() / 2;
    double median = wheel_deltas[middle];
    if (wheel_deltas.size() % 2 == 0) {
      median = (wheel_deltas[middle - 1] + median) * 0.5;
    }

    wheel_odometry_received_ = true;
    last_wheel_odometry_time_ = now;
    if (stair_gait_.phase() == snake_teleop::StairPhase::Traverse &&
      last_stair_wheel_command_rad_s_ > 0.0)
    {
      pending_forward_distance_m_ +=
        median * stair_gait_.parameters().wheel_radius_m;
    }
  }

  bool start_stair_sequence(
    snake_teleop::StairDirection direction,
    std::string & message)
  {
    if (!motor_enabled_) {
      message = "motor power is disabled in the control UI";
      return false;
    }
    if (!control_lift_) {
      message = "lift control is disabled (launch with controller_lift:=true)";
      return false;
    }

    const auto measured = measured_lift_array();
    const auto initial_lifts =
      measured.has_value() ? *measured : commanded_lift_array();
    std::string error;
    if (!stair_gait_.start(direction, initial_lifts, &error)) {
      message = error;
      return false;
    }

    lift_angles_.assign(initial_lifts.begin(), initial_lifts.end());
    pending_forward_distance_m_ = 0.0;
    last_stair_wheel_command_rad_s_ = 0.0;
    current_speed_ = 0.0;
    l_stick_y_ = 0.0;
    triggers_armed_ = false;
    message = std::string("started central-stair ") +
      snake_teleop::StairGait::direction_name(direction) +
      " sequence; keep the robot aligned and clear the lane";
    RCLCPP_INFO(this->get_logger(), "%s", message.c_str());
    return true;
  }

  void cancel_stair_sequence(const std::string & reason)
  {
    const bool was_blocking = stair_gait_.blocks_manual_control();
    const auto measured = measured_lift_array();
    const auto hold_lifts =
      measured.has_value() ? *measured : commanded_lift_array();
    stair_gait_.cancel(hold_lifts);
    lift_angles_.assign(hold_lifts.begin(), hold_lifts.end());
    pending_forward_distance_m_ = 0.0;
    last_stair_wheel_command_rad_s_ = 0.0;
    current_speed_ = 0.0;
    l_stick_y_ = 0.0;
    triggers_armed_ = false;
    if (was_blocking) {
      RCLCPP_WARN(this->get_logger(), "Stair sequence cancelled: %s",
                  reason.c_str());
    }
  }

  std::string stair_status_message() const
  {
    std::ostringstream status;
    status << "phase="
           << snake_teleop::StairGait::phase_name(stair_gait_.phase())
           << " direction="
           << snake_teleop::StairGait::direction_name(stair_gait_.direction())
           << " progress=" << stair_gait_.progress_m() << "/"
           << stair_gait_.traverse_distance_m() << " m";
    if (stair_gait_.has_fault()) {
      status << " reason=" << stair_gait_.fault_reason();
    }
    return status.str();
  }

  bool process_stair_buttons(
    const std::vector<float> & axes,
    const std::vector<int32_t> & buttons)
  {
    bool action_taken = false;
    if (buttons.size() > 2) {
      if (buttons[2] == 1 && triangle_ready_) {
        cancel_stair_sequence("DualSense triangle button");
        triangle_ready_ = false;
        action_taken = true;
      } else if (buttons[2] == 0) {
        triangle_ready_ = true;
      }
    }

    if (axes.size() <= 7) {
      return action_taken;
    }
    const double vertical_dpad = axes[7];
    if (std::abs(vertical_dpad) < 0.25) {
      dpad_up_ready_ = true;
      dpad_down_ready_ = true;
      return action_taken;
    }

    std::string message;
    if (vertical_dpad > 0.5 && dpad_up_ready_) {
      if (!start_stair_sequence(snake_teleop::StairDirection::Up, message)) {
        RCLCPP_WARN(this->get_logger(), "Cannot start stair ascent: %s",
                    message.c_str());
      }
      dpad_up_ready_ = false;
      action_taken = true;
    } else if (vertical_dpad < -0.5 && dpad_down_ready_) {
      if (!start_stair_sequence(snake_teleop::StairDirection::Down, message)) {
        RCLCPP_WARN(this->get_logger(), "Cannot start stair descent: %s",
                    message.c_str());
      }
      dpad_down_ready_ = false;
      action_taken = true;
    }
    return action_taken;
  }

  static std::string urdf_link_name(const std::string & tf_frame)
  {
    const auto separator = tf_frame.find('/');
    return separator == std::string::npos ? tf_frame :
           tf_frame.substr(separator + 1);
  }

  static bool zero_pose_position(
    const KDL::Tree & tree,
    const std::string & link_name,
    KDL::Vector & position)
  {
    KDL::Chain chain;
    const std::string & root_link = tree.getRootSegment()->first;
    if (!tree.getChain(root_link, link_name, chain)) {
      return false;
    }

    KDL::Frame pose = KDL::Frame::Identity();
    for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
      pose = pose * chain.getSegment(i).pose(0.0);
    }

    position = pose.p;
    return true;
  }

  void load_steering_geometry(const std::string & robot_description)
  {
    if (steering_geometry_ready_) {
      return;
    }

    urdf::Model model;
    if (!model.initString(robot_description)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to parse robot_description");
      return;
    }

    KDL::Tree tree;
    if (!kdl_parser::treeFromUrdfModel(model, tree)) {
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to create KDL tree from robot_description");
      return;
    }

    std::vector<KDL::Vector> frame_positions;
    frame_positions.reserve(target_frames_.size());
    for (const auto & frame : target_frames_) {
      KDL::Vector position;
      const std::string link_name = urdf_link_name(frame);
      if (!zero_pose_position(tree, link_name, position)) {
        RCLCPP_ERROR(this->get_logger(),
                     "Link '%s' was not found in robot_description",
                     link_name.c_str());
        return;
      }
      frame_positions.push_back(position);
    }

    std::vector<double> lengths;
    lengths.reserve(frame_positions.size() - 1);
    double total_length = 0.0;
    for (size_t i = 1; i < frame_positions.size(); ++i) {
      const double dx = frame_positions[i].x() - frame_positions[i - 1].x();
      const double dy = frame_positions[i].y() - frame_positions[i - 1].y();
      const double length = std::hypot(dx, dy);
      if (!std::isfinite(length) || length <= 1e-6) {
        RCLCPP_ERROR(this->get_logger(),
                     "Invalid planar segment length between '%s' and '%s'",
                     target_frames_[i - 1].c_str(), target_frames_[i].c_str());
        return;
      }
      lengths.push_back(length);
      total_length += length;
    }

    if (lengths.size() < steer_joints_.size() - 1) {
      RCLCPP_ERROR(this->get_logger(),
                   "Not enough link lengths for constant-curvature control");
      return;
    }

    // steer1..steer4には、一つ前のsteer軸からの間隔を割り当てる。
    // steer_baseより前には同種のsteer軸がないため、同一モジュールである
    // 最初のsteer間隔を代表ピッチとして使う。末端0.115 mはオーバーハングで
    // steer軸間距離ではないため、曲率から関節角への変換には使わない。
    std::vector<double> steer_arc_lengths(steer_joints_.size());
    steer_arc_lengths[0] = lengths[0];
    for (size_t i = 1; i < steer_joints_.size(); ++i) {
      steer_arc_lengths[i] = lengths[i - 1];
    }

    std::vector<double> lower_limits;
    std::vector<double> upper_limits;
    lower_limits.reserve(steer_joints_.size());
    upper_limits.reserve(steer_joints_.size());
    for (const auto & joint_name : steer_joints_) {
      const auto joint = model.getJoint(joint_name);
      if (!joint || !joint->limits) {
        RCLCPP_ERROR(this->get_logger(),
                     "Joint '%s' has no limits in robot_description",
                     joint_name.c_str());
        return;
      }
      lower_limits.push_back(joint->limits->lower);
      upper_limits.push_back(joint->limits->upper);
    }

    steer_arc_lengths_ = std::move(steer_arc_lengths);
    steer_lower_limits_ = std::move(lower_limits);
    steer_upper_limits_ = std::move(upper_limits);
    reference_steer_pitch_ =
      *std::max_element(steer_arc_lengths_.begin(), steer_arc_lengths_.end());
    steering_geometry_ready_ = true;

    RCLCPP_INFO(
        this->get_logger(),
        "Loaded constant-curvature steer pitches from robot_description: "
        "[%.6f, %.6f, %.6f, %.6f] m "
        "(chain total %.6f m, full-stick curvature %.6f 1/m)",
        steer_arc_lengths_[0], steer_arc_lengths_[1], steer_arc_lengths_[2],
        steer_arc_lengths_[3], total_length,
        max_steer_angle_rad_ / reference_steer_pitch_);
  }

  static double apply_center_deadzone(double value, double deadzone)
  {
    value = std::clamp(value, -1.0, 1.0);
    if (std::abs(value) <= deadzone) {
      return 0.0;
    }
    const double magnitude = (std::abs(value) - deadzone) / (1.0 - deadzone);
    return std::copysign(magnitude, value);
  }

  static double trigger_position(double axis)
  {
    return (1.0 - std::clamp(axis, -1.0, 1.0)) / 2.0;
  }

  static double apply_trigger_deadzone(double value, double deadzone)
  {
    if (value <= deadzone) {
      return 0.0;
    }
    return std::clamp((value - deadzone) / (1.0 - deadzone), 0.0, 1.0);
  }

  void reset_joy_control()
  {
    current_speed_ = 0.0;
    l_stick_y_ = 0.0;
    triggers_armed_ = false;
    l1_ready_ = true;
    r1_ready_ = true;
    circle_ready_ = true;
    cross_ready_ = true;
    triangle_ready_ = true;
    dpad_up_ready_ = true;
    dpad_down_ready_ = true;
  }

  void process_latest_joy(double dt)
  {
    const auto & axes = latest_joy_->axes;
    const auto & buttons = latest_joy_->buttons;

    const bool stair_button_action = process_stair_buttons(axes, buttons);
    if (stair_button_action || stair_gait_.blocks_manual_control()) {
      current_speed_ = 0.0;
      l_stick_y_ = 0.0;
      return;
    }

    // ROS joy reports the horizontal stick axis opposite to the robot's
    // positive-yaw convention: pushing left must request a left turn.
    l_stick_y_ = -apply_center_deadzone(axes[0], stick_deadzone_);

    // 起動直後のtrigger軸は0.0になることがある。L2/R2の両方が一度
    // released側へ来るまで走行をarmせず、片側だけの初期値で走らせない。
    const double l2_raw = trigger_position(axes[2]);
    const double r2_raw = trigger_position(axes[5]);
    if (!triggers_armed_) {
      if (l2_raw <= trigger_deadzone_ && r2_raw <= trigger_deadzone_) {
        triggers_armed_ = true;
      }
      current_speed_ = 0.0;
    } else {
      const double l2 = apply_trigger_deadzone(l2_raw, trigger_deadzone_);
      const double r2 = apply_trigger_deadzone(r2_raw, trigger_deadzone_);
      current_speed_ = (r2 - l2) * max_wheel_speed_;
    }

    if (buttons[5] == 1 && r1_ready_) {
      target_lift_idx_ = std::min(
        target_lift_idx_ + 1,
        static_cast<int>(snake_teleop::kLiftJointCount) - 1);
      r1_ready_ = false;
      RCLCPP_INFO(this->get_logger(), "Selected Lift: %d", target_lift_idx_);
    } else if (buttons[5] == 0) {
      r1_ready_ = true;
    }

    if (buttons[4] == 1 && l1_ready_) {
      target_lift_idx_ = std::max(
        target_lift_idx_ - 1,
        static_cast<int>(snake_teleop::kLiftJointCount - active_lift_count_));
      l1_ready_ = false;
      RCLCPP_INFO(this->get_logger(), "Selected Lift: %d", target_lift_idx_);
    } else if (buttons[4] == 0) {
      l1_ready_ = true;
    }

    const double lift_input = apply_center_deadzone(axes[4], stick_deadzone_);
    lift_angles_[target_lift_idx_] += lift_input * lift_rate_rad_s_ * dt;

    if (buttons[1] == 1 && circle_ready_) {
      lift_angles_[target_lift_idx_] += STEP_ANGLE;
      circle_ready_ = false;
      RCLCPP_INFO(this->get_logger(), "Lift[%d] UP: %.2f", target_lift_idx_,
                  lift_angles_[target_lift_idx_]);
    } else if (buttons[1] == 0) {
      circle_ready_ = true;
    }

    if (buttons[0] == 1 && cross_ready_) {
      lift_angles_[target_lift_idx_] -= STEP_ANGLE;
      cross_ready_ = false;
      RCLCPP_INFO(this->get_logger(), "Lift[%d] DOWN: %.2f", target_lift_idx_,
                  lift_angles_[target_lift_idx_]);
    } else if (buttons[0] == 0) {
      cross_ready_ = true;
    }

    lift_angles_[target_lift_idx_] =
      std::clamp(lift_angles_[target_lift_idx_], -1.2, 1.2);
    if (buttons[3] == 1) {
      lift_angles_.assign(snake_teleop::kLiftJointCount, 0.0);
    }
  }

  void publish_lift_commands()
  {
    if (!control_lift_ || !motor_enabled_) {
      return;
    }
    for (size_t i = 0; i < lift_joints_.size(); ++i) {
      const auto publisher = pubs_.find(lift_joints_[i]);
      if (publisher == pubs_.end()) {
        continue;
      }
      auto msg = std_msgs::msg::Float64();
      const size_t first_active = lift_joints_.size() - active_lift_count_;
      msg.data = i >= first_active ? lift_angles_[i] * lift_signs_[i] : 0.0;
      publisher->second->publish(msg);
    }
  }

  void publish_wheel_commands()
  {
    for (const auto & name : wheel_joints_) {
      auto msg = std_msgs::msg::Float64();
      msg.data = motor_enabled_ ?
        ((name.find("right") != std::string::npos) ? -current_speed_ :
        current_speed_) * wheel_command_sign_ : 0.0;
      pubs_[name]->publish(msg);
    }
  }

  void publish_steer_commands()
  {
    if (!steering_geometry_ready_) {
      return;
    }

    // 離散的な一定曲率モデル:
    //   kappa = u * theta_max / s_ref
    //   theta_i = kappa * s_i
    // uはデッドゾーン処理後の左スティック[-1, 1]、s_iはURDFから得た
    // 各steerの担当弧長。等間隔モジュールなら全steerが同じ相対角になる。
    const double curvature =
      l_stick_y_ * max_steer_angle_rad_ / reference_steer_pitch_;

    for (size_t i = 0; i < steer_joints_.size(); ++i) {
      const double lower =
        std::max(steer_lower_limits_[i], -max_steer_angle_rad_);
      const double upper =
        std::min(steer_upper_limits_[i], max_steer_angle_rad_);

      auto msg = std_msgs::msg::Float64();
      const double target = ui_manual_steering_ ? ui_steer_angles_[i] :
        curvature * steer_arc_lengths_[i];
      msg.data = motor_enabled_ ? std::clamp(target, lower, upper) : 0.0;
      pubs_[steer_joints_[i]]->publish(msg);
    }
  }

  void timer_callback()
  {
    if (!initialized_) {
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    const double dt = std::clamp(
        std::chrono::duration<double>(now - last_timer_time_).count(), 0.0,
        0.1);
    last_timer_time_ = now;

    const bool joy_fresh =
      joy_received_ &&
      std::chrono::duration<double>(now - last_joy_time_).count() <=
      joy_timeout_sec_;
    if (joy_fresh) {
      process_latest_joy(dt);
    } else {
      if (joy_was_fresh_) {
        RCLCPP_WARN(this->get_logger(),
                    "Joy input timed out; commanding zero wheel speed and "
                    "neutral steer");
      }
      reset_joy_control();
    }
    joy_was_fresh_ = joy_fresh;

    if (stair_gait_.blocks_manual_control()) {
      std::optional<double> forward_distance;
      if (wheel_odometry_received_) {
        const double odometry_age =
          std::chrono::duration<double>(now - last_wheel_odometry_time_)
          .count();
        if (odometry_age <= joint_state_timeout_sec_) {
          forward_distance = pending_forward_distance_m_;
        }
      }
      pending_forward_distance_m_ = 0.0;

      const auto previous_phase = stair_gait_.phase();
      const auto stair_command =
        stair_gait_.update(dt, forward_distance, measured_lift_array());
      lift_angles_.assign(stair_command.lift_positions_rad.begin(),
                          stair_command.lift_positions_rad.end());
      current_speed_ = stair_command.wheel_speed_rad_s;
      last_stair_wheel_command_rad_s_ = stair_command.wheel_speed_rad_s;
      l_stick_y_ = 0.0;

      if (stair_gait_.phase() != previous_phase) {
        RCLCPP_INFO(
            this->get_logger(), "Stair %s: %s -> %s (%.2f / %.2f m)",
            snake_teleop::StairGait::direction_name(stair_gait_.direction()),
            snake_teleop::StairGait::phase_name(previous_phase),
            snake_teleop::StairGait::phase_name(stair_gait_.phase()),
            stair_gait_.progress_m(), stair_gait_.traverse_distance_m());
        if (stair_gait_.has_fault()) {
          RCLCPP_ERROR(this->get_logger(), "Stair sequence stopped safely: %s",
                       stair_gait_.fault_reason().c_str());
        } else if (stair_gait_.phase() == snake_teleop::StairPhase::Complete) {
          triggers_armed_ = false;
          RCLCPP_INFO(this->get_logger(),
                      "Central-stair sequence complete; manual control ready");
        }
      }
    } else {
      last_stair_wheel_command_rad_s_ = 0.0;
      pending_forward_distance_m_ = 0.0;
    }

    // robot_descriptionの受信状態に関係なく安全停止できるようwheelは配信する。
    publish_wheel_commands();
    publish_steer_commands();
    publish_lift_commands();
  }

  // メンバ変数
  bool initialized_;
  std::vector<std::string> steer_joints_, lift_joints_, wheel_joints_,
    target_frames_;
  std::vector<double> lift_signs_;
  std::vector<double> last_ui_lift_angles_;
  std::vector<double> ui_steer_angles_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr>
  pubs_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
    joint_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr ui_lift_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ui_manual_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ui_motor_enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
    ui_manual_angles_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stairs_up_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stairs_down_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stairs_cancel_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stairs_status_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<double> steer_arc_lengths_;
  std::vector<double> steer_lower_limits_;
  std::vector<double> steer_upper_limits_;
  double reference_steer_pitch_ = 0.0;
  bool steering_geometry_ready_ = false;
  sensor_msgs::msg::Joy::SharedPtr latest_joy_;
  std::chrono::steady_clock::time_point last_joy_time_;
  std::chrono::steady_clock::time_point last_timer_time_;
  std::chrono::steady_clock::time_point last_joint_state_time_;
  std::chrono::steady_clock::time_point last_wheel_odometry_time_;
  snake_teleop::StairGait stair_gait_;
  std::map<std::string, double> measured_joint_positions_;
  std::map<std::string, double> previous_wheel_positions_;
  std::string joint_state_topic_ = "/joint_states_sim";
  double l_stick_y_ = 0.0;
  double current_speed_ = 0.0;
  double stick_deadzone_ = 0.1;
  double trigger_deadzone_ = 0.05;
  double joy_timeout_sec_ = 0.25;
  double max_wheel_speed_ = 7.5;
  double wheel_command_sign_ = 1.0;
  double max_steer_angle_rad_ = 0.5235987756;
  double lift_rate_rad_s_ = 1.0;
  double pending_forward_distance_m_ = 0.0;
  double last_stair_wheel_command_rad_s_ = 0.0;
  double joint_state_timeout_sec_ = 0.25;
  double maximum_wheel_delta_rad_ = 1.0;
  bool joy_received_ = false;
  bool joy_was_fresh_ = false;
  bool triggers_armed_ = false;
  bool control_lift_ = true;
  bool ui_manual_steering_ = false;
  bool motor_enabled_ = true;
  size_t active_lift_count_ = snake_teleop::kLiftJointCount;
  bool joint_state_received_ = false;
  bool wheel_odometry_received_ = false;
  int target_lift_idx_ = 0;         // 現在選択中の Lift 関節 (0~3)
  std::vector<double> lift_angles_; // 各 Lift 関節の現在の角度（5個分）
  bool l1_ready_ = true;            // ボタン押しっぱなし防止用
  bool r1_ready_ = true;
  bool circle_ready_ = true;
  bool cross_ready_ = true;
  bool triangle_ready_ = true;
  bool dpad_up_ready_ = true;
  bool dpad_down_ready_ = true;
  const double STEP_ANGLE = 0.087; // 1回押すごとに動く角度 (約5度)
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SnakeController>());
  rclcpp::shutdown();
  return 0;
}
