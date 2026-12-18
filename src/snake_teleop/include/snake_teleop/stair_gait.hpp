#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>

namespace snake_teleop
{

constexpr std::size_t kLiftJointCount = 4;
constexpr std::size_t kModuleCount = kLiftJointCount + 1;
constexpr std::size_t kRiserCount = 9;

enum class StairDirection { Up, Down };

enum class StairPhase { Idle, Prepare, Traverse, Level, Complete, Fault };

struct StairGaitParameters
{
  // Geometry of the 9-step, 30-deg stair model (new_stairs) in world.sdf.
  // Values are relative to the front edge of Step 1 (X = -1.232025 m).
  std::array<double, kRiserCount> riser_positions_m{
    0.0, 0.277128, 0.554256, 0.831384, 1.108513,
    1.385641, 1.662769, 1.939897, 2.217025};
  std::array<double, kRiserCount> riser_heights_m{
    0.137, 0.160, 0.160, 0.160, 0.160, 0.160, 0.160, 0.160, 0.160};
  double stair_run_m = 2.492025;
  double module_pitch_m = 0.3125;
  double riser_blend_m = 0.320;
  double clearance_m = 0.250;

  double max_body_pitch_rad = 1.20;
  double max_lift_angle_rad = 1.55;
  double max_lift_rate_rad_s = 2.20;
  double wheel_speed_rad_s = 3.0;
  double descent_wheel_speed_rad_s = 2.2;
  double wheel_radius_m = 0.040;
  double nominal_drive_efficiency = 0.75;

  double prepare_duration_s = 1.50;
  double prepare_timeout_s = 4.00;
  double level_duration_s = 1.50;
  double level_timeout_s = 4.00;
  double sequence_timeout_s = 180.0;
  double joint_tolerance_rad = 0.10;
  double pause_for_joint_error_rad = 0.75;

  double lane_center_y_m = 0.223;
  double lane_y_gain = 2.5;
  double lane_yaw_gain = 3.5;
  double max_wheel_diff_rad_s = 0.8;
  double lane_heading_gain = 1.8;
  double max_lane_heading_rad = 0.30;
  double lane_steer_gain = 0.45;
  double max_stair_steer_rad = 0.14;
  double wheel_accel_rad_s2 = 6.0;
  double wheel_decel_rad_s2 = 25.0;

  double stair_start_x_m = -1.232025;
  double stair_top_back_x_m = 1.260000;
  double upper_floor_z_m = 1.400;
  double envelope_margin_m = 0.015;
  double entry_ramp_m = 0.250;
  double sag_gain = 0.45;
  double max_sag_comp_rad = 0.16;
  double stall_speed_threshold_m_s = 0.015;
  double stall_detect_time_s = 0.60;
  double stall_recovery_duration_s = 0.80;
  double max_roll_deg = 35.0;
  double roll_fault_time_s = 0.25;
  double arch_amplitude_rad = 0.90;
  double arch_period_s = 2.40;
  double descent_arch_amplitude_rad = 0.0;
  double max_head_down_pitch_rad = 0.60;
};

struct ModulePose
{
  double x_m = 0.0;
  double y_m = 0.0;
  double z_m = 0.0;
};

struct StairCommand
{
  std::array<double, kLiftJointCount> lift_positions_rad{};
  double wheel_speed_rad_s = 0.0;
  double left_wheel_speed_rad_s = 0.0;
  double right_wheel_speed_rad_s = 0.0;
  double steer_angle_rad = 0.0;
  double progress_m = 0.0;
  StairPhase phase = StairPhase::Idle;
};

class StairGait {
public:
  explicit StairGait(StairGaitParameters parameters = {});

  bool start(
    StairDirection direction,
    const std::array<double, kLiftJointCount> & current_lifts_rad,
    std::string *error = nullptr);

  void
  cancel(const std::array<double, kLiftJointCount> & current_lifts_rad = {});

  StairCommand update(
    double dt_s,
    std::optional<double> forward_distance_delta_m,
    const std::optional<std::array<double, kLiftJointCount>>
    & measured_lifts_rad = std::nullopt,
    const std::optional<std::array<ModulePose, kModuleCount>>
    & module_poses_m = std::nullopt,
    const std::optional<std::array<double, 2>>
    & end_rolls_deg = std::nullopt);

  std::array<double, kLiftJointCount> profile(
    double progress_m,
    StairDirection direction) const;

  double traverse_distance_m() const;
  StairPhase phase() const {return phase_;}
  StairDirection direction() const {return direction_;}
  double progress_m() const {return progress_m_;}
  double sequence_elapsed_s() const {return sequence_elapsed_s_;}
  std::size_t closed_loop_stage() const {return closed_loop_stage_;}
  double stage_elapsed_s() const {return stage_elapsed_s_;}
  const char * closed_loop_stage_name() const;
  bool is_running() const;
  bool blocks_manual_control() const;
  bool has_fault() const {return phase_ == StairPhase::Fault;}
  const std::string & fault_reason() const {return fault_reason_;}
  const StairGaitParameters & parameters() const {return parameters_;}

  static const char * phase_name(StairPhase phase);
  static const char * direction_name(StairDirection direction);

private:
  static double smoothstep(double value);
  static double smoothstep_derivative(double value);
  static bool finite_array(const std::array<double, kLiftJointCount> & values);

  double body_pitch(double route_position_m, StairDirection direction) const;
  bool target_reached(
    const std::array<double, kLiftJointCount> & target,
    const std::optional<std::array<double, kLiftJointCount>> & measured,
    double tolerance_rad) const;
  void slew_towards(
    const std::array<double, kLiftJointCount> & target,
    double dt_s);
  StairCommand command(double wheel_speed_rad_s) const;
  StairCommand command_differential(
    double left_wheel_speed_rad_s,
    double right_wheel_speed_rad_s,
    double steer_angle_rad = 0.0) const;
  double envelope_z_up(double x_m) const;
  double envelope_z_down(double x_m) const;
  std::array<ModulePose, kModuleCount> compute_wheel_centers(
    const std::array<ModulePose, kModuleCount> & module_poses_m,
    StairDirection direction) const;
  StairCommand update_closed_loop(
    double dt_s,
    const std::optional<std::array<double, kLiftJointCount>>
    & measured_lifts_rad,
    const std::array<ModulePose, kModuleCount> & module_poses_m);
  StairCommand apply_lane_tracking(
    double forward_wheel_speed_rad_s,
    double dir_sign,
    const std::array<ModulePose, kModuleCount> & module_poses_m) const;
  double ramp_wheel_speed(double target_speed_rad_s, double dt_s);
  void set_closed_loop_stage(std::size_t stage);
  void enter_phase(StairPhase phase);
  void fault(const std::string & reason);
  bool validate_parameters(std::string *error) const;

  StairGaitParameters parameters_;
  StairDirection direction_ = StairDirection::Up;
  StairPhase phase_ = StairPhase::Idle;
  std::array<double, kLiftJointCount> lift_targets_rad_{};
  std::array<double, kLiftJointCount> prepare_goal_rad_{};
  double progress_m_ = 0.0;
  double phase_elapsed_s_ = 0.0;
  double sequence_elapsed_s_ = 0.0;
  std::size_t closed_loop_stage_ = 0;
  double stage_elapsed_s_ = 0.0;
  double current_wheel_cmd_rad_s_ = 0.0;
  double prev_mean_x_m_ = 0.0;
  bool has_prev_mean_x_ = false;
  double stall_accum_s_ = 0.0;
  double recovery_remaining_s_ = 0.0;
  int recovery_module_idx_ = -1;
  double roll_fault_accum_s_ = 0.0;
  double arch_wave_time_s_ = 0.0;
  std::string fault_reason_;
};

} // namespace snake_teleop
