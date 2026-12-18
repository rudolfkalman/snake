#include "snake_teleop/stair_gait.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace snake_teleop
{

namespace
{

constexpr double kMaximumTimerStepS = 0.1;
constexpr double kWheelOffsetXInBaseM = 0.0;
constexpr double kWheelOffsetZInBaseM = 0.0;
constexpr double kModuleYOffsetStepM = 0.0;
constexpr double kTwoPi = 6.28318530717958647692;

double clamp_symmetric(double value, double limit)
{
  return std::clamp(value, -limit, limit);
}

bool finite_poses(const std::array<ModulePose, kModuleCount> & poses)
{
  return std::all_of(poses.begin(), poses.end(), [](const ModulePose & pose) {
             return std::isfinite(pose.x_m) && std::isfinite(pose.y_m) &&
                    std::isfinite(pose.z_m);
         });
}

double local_smoothstep(double value)
{
  value = std::clamp(value, 0.0, 1.0);
  return value * value * (3.0 - 2.0 * value);
}

double theta_down_at_x(
  double x_w_m,
  double x_nose0_m,
  double x_nose8_m,
  double slope_rad)
{
  const double upper_bend_start_x = x_nose8_m - 0.015;
  const double upper_bend_end_x = x_nose8_m - 0.195;
  const double lower_flat_start_x = x_nose0_m + 0.280;
  const double lower_flat_end_x = x_nose0_m - 0.020;

  if (x_w_m >= upper_bend_start_x) {
    return 0.0;
  }
  if (x_w_m >= upper_bend_end_x) {
    return slope_rad * local_smoothstep((upper_bend_start_x - x_w_m) / 0.180);
  }
  if (x_w_m >= lower_flat_start_x) {
    return slope_rad;
  }
  if (x_w_m >= lower_flat_end_x) {
    return slope_rad *
           (1.0 - local_smoothstep((lower_flat_start_x - x_w_m) / 0.300));
  }
  return 0.0;
}

} // namespace

StairGait::StairGait(StairGaitParameters parameters)
: parameters_(std::move(parameters)) {}

bool StairGait::validate_parameters(std::string *error) const
{
  const auto reject = [error](const char *message) {
      if (error != nullptr) {
        *error = message;
      }
      return false;
    };

  if (!(parameters_.stair_run_m > 0.0) || !(parameters_.module_pitch_m > 0.0) ||
    !(parameters_.riser_blend_m > 0.0) || !(parameters_.wheel_radius_m > 0.0))
  {
    return reject("stair and robot lengths must be positive");
  }
  if (!(parameters_.max_body_pitch_rad > 0.0) ||
    !(parameters_.max_lift_angle_rad > 0.0) ||
    !(parameters_.max_lift_rate_rad_s > 0.0))
  {
    return reject("stair joint limits and rate must be positive");
  }
  if (parameters_.active_lift_count == 0 ||
    parameters_.active_lift_count > kLiftJointCount)
  {
    return reject("active lift count must be between one and four");
  }
  if (!(parameters_.wheel_speed_rad_s > 0.0) ||
    !(parameters_.descent_wheel_speed_rad_s > 0.0) ||
    !(parameters_.nominal_drive_efficiency > 0.0))
  {
    return reject("stair drive speed and efficiency must be positive");
  }
  if (!(parameters_.prepare_duration_s >= 0.0) ||
    !(parameters_.prepare_timeout_s >= parameters_.prepare_duration_s) ||
    !(parameters_.level_duration_s >= 0.0) ||
    !(parameters_.level_timeout_s >= parameters_.level_duration_s) ||
    !(parameters_.sequence_timeout_s > 0.0) ||
    !(parameters_.joint_tolerance_rad > 0.0) ||
    !(parameters_.pause_for_joint_error_rad > 0.0))
  {
    return reject("stair phase durations are inconsistent");
  }
  if (!std::isfinite(parameters_.lane_center_y_m) ||
    !(parameters_.lane_y_gain >= 0.0) ||
    !(parameters_.lane_yaw_gain >= 0.0) ||
    !(parameters_.max_wheel_diff_rad_s >= 0.0) ||
    !std::isfinite(parameters_.lane_heading_gain) ||
    !(parameters_.lane_heading_gain >= 0.0) ||
    !std::isfinite(parameters_.max_lane_heading_rad) ||
    !(parameters_.max_lane_heading_rad > 0.0 &&
    parameters_.max_lane_heading_rad <= 0.75) ||
    !std::isfinite(parameters_.lane_steer_gain) ||
    !(parameters_.lane_steer_gain >= 0.0) ||
    !std::isfinite(parameters_.max_stair_steer_rad) ||
    !(parameters_.max_stair_steer_rad >= 0.0 &&
    parameters_.max_stair_steer_rad <= 0.35) ||
    !(parameters_.wheel_accel_rad_s2 > 0.0) ||
    !(parameters_.wheel_decel_rad_s2 > 0.0))
  {
    return reject("stair lane tracking parameters are invalid");
  }
  if (!std::isfinite(parameters_.stair_start_x_m) ||
    !std::isfinite(parameters_.stair_top_back_x_m) ||
    !(parameters_.stair_top_back_x_m > parameters_.stair_start_x_m) ||
    !std::isfinite(parameters_.upper_floor_z_m) ||
    !(parameters_.envelope_margin_m >= 0.0) ||
    !(parameters_.entry_ramp_m > 0.0) ||
    !(parameters_.sag_gain >= 0.0) ||
    !(parameters_.max_sag_comp_rad >= 0.0) ||
    !(parameters_.stall_speed_threshold_m_s >= 0.0) ||
    !(parameters_.stall_detect_time_s > 0.0) ||
    !(parameters_.stall_recovery_duration_s >= 0.0) ||
    !(parameters_.max_roll_deg > 0.0) ||
    !(parameters_.roll_fault_time_s >= 0.0) ||
    !std::isfinite(parameters_.arch_amplitude_rad) ||
    !(parameters_.arch_amplitude_rad >= 0.0 &&
    parameters_.arch_amplitude_rad <= 1.25) ||
    !(parameters_.arch_period_s > 0.2) ||
    !std::isfinite(parameters_.descent_arch_amplitude_rad) ||
    !(parameters_.descent_arch_amplitude_rad >= 0.0 &&
    parameters_.descent_arch_amplitude_rad <= 1.10) ||
    !std::isfinite(parameters_.max_head_down_pitch_rad) ||
    !(parameters_.max_head_down_pitch_rad >= 0.0 &&
    parameters_.max_head_down_pitch_rad <= 0.60))
  {
    return reject("stair closed-loop parameters are invalid");
  }

  double previous_position = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < parameters_.riser_positions_m.size(); ++i) {
    const double position = parameters_.riser_positions_m[i];
    const double height = parameters_.riser_heights_m[i];
    if (!std::isfinite(position) || !std::isfinite(height) ||
      position < previous_position || position < 0.0 ||
      position > parameters_.stair_run_m || height <= 0.0)
    {
      return reject("central stair riser geometry is invalid");
    }
    previous_position = position;
  }
  return true;
}

bool StairGait::start(
  StairDirection direction,
  const std::array<double, kLiftJointCount> & current_lifts_rad,
  std::string *error)
{
  if (is_running()) {
    if (error != nullptr) {
      *error = "a stair sequence is already running";
    }
    return false;
  }
  if (phase_ == StairPhase::Fault) {
    if (error != nullptr) {
      *error = "cancel the faulted sequence before restarting";
    }
    return false;
  }
  if (!finite_array(current_lifts_rad)) {
    if (error != nullptr) {
      *error = "current lift positions contain a non-finite value";
    }
    return false;
  }
  if (!validate_parameters(error)) {
    return false;
  }

  direction_ = direction;
  progress_m_ = 0.0;
  sequence_elapsed_s_ = 0.0;
  phase_elapsed_s_ = 0.0;
  closed_loop_stage_ = 0;
  stage_elapsed_s_ = 0.0;
  current_wheel_cmd_rad_s_ = 0.0;
  prev_mean_x_m_ = 0.0;
  has_prev_mean_x_ = false;
  stall_accum_s_ = 0.0;
  recovery_remaining_s_ = 0.0;
  recovery_module_idx_ = -1;
  roll_fault_accum_s_ = 0.0;
  arch_wave_time_s_ = 0.0;
  fault_reason_.clear();
  for (std::size_t i = 0; i < kLiftJointCount; ++i) {
    lift_targets_rad_[i] =
      clamp_symmetric(current_lifts_rad[i], parameters_.max_lift_angle_rad);
  }
  prepare_goal_rad_.fill(0.0);
  phase_ = StairPhase::Prepare;
  return true;
}

void StairGait::cancel(
  const std::array<double, kLiftJointCount> & current_lifts_rad)
{
  if (finite_array(current_lifts_rad)) {
    for (std::size_t i = 0; i < kLiftJointCount; ++i) {
      lift_targets_rad_[i] =
        clamp_symmetric(current_lifts_rad[i], parameters_.max_lift_angle_rad);
    }
  }
  progress_m_ = 0.0;
  phase_elapsed_s_ = 0.0;
  sequence_elapsed_s_ = 0.0;
  closed_loop_stage_ = 0;
  stage_elapsed_s_ = 0.0;
  current_wheel_cmd_rad_s_ = 0.0;
  prev_mean_x_m_ = 0.0;
  has_prev_mean_x_ = false;
  stall_accum_s_ = 0.0;
  recovery_remaining_s_ = 0.0;
  recovery_module_idx_ = -1;
  roll_fault_accum_s_ = 0.0;
  arch_wave_time_s_ = 0.0;
  fault_reason_.clear();
  phase_ = StairPhase::Idle;
}

double StairGait::smoothstep(double value)
{
  value = std::clamp(value, 0.0, 1.0);
  return value * value * (3.0 - 2.0 * value);
}

double StairGait::smoothstep_derivative(double value)
{
  if (value <= 0.0 || value >= 1.0) {
    return 0.0;
  }
  return 6.0 * value * (1.0 - value);
}

bool StairGait::finite_array(
  const std::array<double, kLiftJointCount> & values)
{
  return std::all_of(values.begin(), values.end(),
           [](double value) {return std::isfinite(value);});
}

double StairGait::body_pitch(
  double route_position_m,
  StairDirection direction) const
{
  double height_gradient = 0.0;
  for (std::size_t i = 0; i < parameters_.riser_positions_m.size(); ++i) {
    const std::size_t geometry_index =
      direction == StairDirection::Up ?
      i :
      parameters_.riser_positions_m.size() - 1U - i;
    const double position =
      direction == StairDirection::Up ?
      parameters_.riser_positions_m[geometry_index] :
      parameters_.stair_run_m -
      parameters_.riser_positions_m[geometry_index];
    const double window_start = position - parameters_.riser_blend_m * 0.85;
    const double normalized =
      (route_position_m - window_start) / parameters_.riser_blend_m;
    height_gradient += parameters_.riser_heights_m[geometry_index] /
      parameters_.riser_blend_m *
      smoothstep_derivative(normalized);
  }

  const double magnitude = std::min(std::atan(std::max(0.0, height_gradient)),
                                    parameters_.max_body_pitch_rad);
  // In this URDF a negative rotation about +Y raises the child in +Z.
  return direction == StairDirection::Up ? -magnitude : magnitude;
}

std::array<double, kLiftJointCount>
StairGait::profile(double progress_m, StairDirection direction) const
{
  progress_m = std::max(0.0, progress_m);
  std::array<double, kModuleCount> module_pitch_rad{};
  const double module_span_m =
    static_cast<double>(kModuleCount - 1U) * parameters_.module_pitch_m;

  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double distance_behind_head_m =
      module_span_m - static_cast<double>(i) * parameters_.module_pitch_m;
    module_pitch_rad[i] =
      body_pitch(progress_m - distance_behind_head_m, direction);
  }

  std::array<double, kLiftJointCount> result{};
  for (std::size_t i = 0; i < kLiftJointCount; ++i) {
    const std::size_t first_active = kLiftJointCount - parameters_.active_lift_count;
    if (i >= first_active) {
      result[i] = clamp_symmetric(module_pitch_rad[i + 1U] - module_pitch_rad[i],
                                  parameters_.max_lift_angle_rad);
    }
  }
  return result;
}

double StairGait::envelope_z_up(double x_m) const
{
  const double r_w = parameters_.wheel_radius_m;
  const double x_nose0 = parameters_.stair_start_x_m;
  const double x_nose8 = x_nose0 + parameters_.riser_positions_m.back();
  const double x_end = parameters_.stair_top_back_x_m;

  double total_height = 0.0;
  for (double h : parameters_.riser_heights_m) {
    total_height += h;
  }
  const double h0 = parameters_.riser_heights_m.front();
  const double slope = (total_height - h0) / (x_nose8 - x_nose0);
  const double cos_slope = std::cos(std::atan(slope));
  const double z_tan0 = h0 + r_w / cos_slope;
  const double z_tan8 = total_height + r_w / cos_slope;
  const double margin = parameters_.envelope_margin_m;
  const double z_top9 = total_height + r_w + margin;
  const double z_upper_floor = parameters_.upper_floor_z_m + r_w;

  const double d_entry = parameters_.entry_ramp_m;
  if (x_m <= x_nose0 - d_entry) {
    return r_w;
  }
  if (x_m < x_nose0) {
    const double t = (x_m - (x_nose0 - d_entry)) / d_entry;
    return r_w + (z_tan0 + margin - r_w) * smoothstep(t);
  }
  if (x_m <= x_nose8) {
    return z_tan0 + margin + (x_m - x_nose0) * slope;
  }
  if (x_m < x_end) {
    const double t = (x_m - x_nose8) / (x_end - x_nose8);
    return (z_tan8 + margin) + (z_top9 - (z_tan8 + margin)) * smoothstep(t);
  }
  if (x_m <= x_end + 0.25) {
    const double t = (x_m - x_end) / 0.25;
    return z_top9 - (z_top9 - z_upper_floor) * smoothstep(t);
  }
  return z_upper_floor;
}

double StairGait::envelope_z_down(double x_m) const
{
  const double r_w = parameters_.wheel_radius_m;
  const double x_nose0 = parameters_.stair_start_x_m;
  const double x_nose8 = x_nose0 + parameters_.riser_positions_m.back();
  const double x_end = parameters_.stair_top_back_x_m;

  double total_height = 0.0;
  for (double h : parameters_.riser_heights_m) {
    total_height += h;
  }
  const double h0 = parameters_.riser_heights_m.front();
  const double slope = (total_height - h0) / (x_nose8 - x_nose0);
  const double cos_slope = std::cos(std::atan(slope));
  const double z_tan0 = h0 + r_w / cos_slope;
  const double z_tan8 = total_height + r_w / cos_slope;
  const double z_top9 = total_height + r_w;
  const double z_upper_floor = parameters_.upper_floor_z_m + r_w;

  if (x_m >= x_end) {
    return z_upper_floor;
  }
  if (x_m >= x_end - 0.04) {
    const double t = (x_end - x_m) / 0.04;
    return z_upper_floor + (z_top9 - z_upper_floor) * smoothstep(t);
  }
  if (x_m > x_nose8) {
    const double t = (x_end - 0.04 - x_m) / ((x_end - 0.04) - x_nose8);
    return z_top9 + (z_tan8 - z_top9) * smoothstep(t);
  }
  if (x_m >= x_nose0) {
    return z_tan0 + (x_m - x_nose0) * slope;
  }
  if (x_m >= x_nose0 - parameters_.entry_ramp_m) {
    const double t = (x_nose0 - x_m) / parameters_.entry_ramp_m;
    return z_tan0 - (z_tan0 - r_w) * smoothstep(t);
  }
  return r_w;
}

std::array<ModulePose, kModuleCount> StairGait::compute_wheel_centers(
  const std::array<ModulePose, kModuleCount> & module_poses_m,
  StairDirection direction) const
{
  const double dir_sign = direction == StairDirection::Up ? 1.0 : -1.0;
  std::array<ModulePose, kModuleCount> wheels{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const std::size_t i_prev = i > 0 ? i - 1U : 0U;
    const std::size_t i_next = i + 1U < kModuleCount ? i + 1U : i;
    const double dx = dir_sign * (module_poses_m[i_next].x_m - module_poses_m[i_prev].x_m);
    const double dz = module_poses_m[i_next].z_m - module_poses_m[i_prev].z_m;
    const double theta = -std::atan2(dz, std::max(0.05, dx));
    const double c = std::cos(theta);
    const double s = std::sin(theta);

    wheels[i].x_m =
      module_poses_m[i].x_m +
      dir_sign * (kWheelOffsetXInBaseM * c - kWheelOffsetZInBaseM * s);
    wheels[i].y_m = module_poses_m[i].y_m;
    wheels[i].z_m =
      module_poses_m[i].z_m - kWheelOffsetXInBaseM * s + kWheelOffsetZInBaseM * c;
  }
  return wheels;
}

double StairGait::ramp_wheel_speed(double target_speed_rad_s, double dt_s)
{
  const double delta = target_speed_rad_s - current_wheel_cmd_rad_s_;
  const bool same_sign = (current_wheel_cmd_rad_s_ == 0.0) ||
    ((current_wheel_cmd_rad_s_ > 0.0) == (target_speed_rad_s >= 0.0));
  const bool accelerating = same_sign &&
    (std::abs(target_speed_rad_s) > std::abs(current_wheel_cmd_rad_s_));
  const double rate = accelerating ?
    parameters_.wheel_accel_rad_s2 :
    parameters_.wheel_decel_rad_s2;
  const double max_step = rate * dt_s;
  current_wheel_cmd_rad_s_ += std::clamp(delta, -max_step, max_step);
  return current_wheel_cmd_rad_s_;
}

StairCommand StairGait::apply_lane_tracking(
  double forward_wheel_speed_rad_s,
  double dir_sign,
  const std::array<ModulePose, kModuleCount> & module_poses_m) const
{
  if (forward_wheel_speed_rad_s < 0.0) {
    return command(forward_wheel_speed_rad_s);
  }
  if (forward_wheel_speed_rad_s == 0.0) {
    return command(0.0);
  }

  double y_sum = 0.0;
  std::array<double, kModuleCount> y_corr{};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double offset =
      kModuleYOffsetStepM * (static_cast<double>(i) - 2.0) * dir_sign;
    y_corr[i] = module_poses_m[i].y_m - offset;
    y_sum += y_corr[i];
  }
  const double y_avg = y_sum / static_cast<double>(kModuleCount);

  const double dx_body =
    dir_sign * (module_poses_m.back().x_m - module_poses_m.front().x_m);
  const double dy_body = dir_sign * (y_corr.back() - y_corr.front());
  const double yaw_err = std::atan2(dy_body, std::max(0.10, dx_body));
  const double y_err_left = dir_sign * (parameters_.lane_center_y_m - y_avg);

  const double target_yaw_left = clamp_symmetric(
    parameters_.lane_heading_gain * y_err_left,
    parameters_.max_lane_heading_rad);
  const double heading_err = target_yaw_left - yaw_err;

  const double u_diff = clamp_symmetric(
    parameters_.lane_yaw_gain * heading_err,
    parameters_.max_wheel_diff_rad_s);
  const double steer_angle = clamp_symmetric(
    parameters_.lane_steer_gain * heading_err,
    parameters_.max_stair_steer_rad);

  const double left_speed = std::max(0.0, forward_wheel_speed_rad_s - u_diff);
  const double right_speed = std::max(0.0, forward_wheel_speed_rad_s + u_diff);
  return command_differential(left_speed, right_speed, steer_angle);
}

void StairGait::set_closed_loop_stage(std::size_t stage)
{
  if (closed_loop_stage_ != stage) {
    closed_loop_stage_ = stage;
    stage_elapsed_s_ = 0.0;
    arch_wave_time_s_ = 0.0;
  }
}

bool StairGait::target_reached(
  const std::array<double, kLiftJointCount> & target,
  const std::optional<std::array<double, kLiftJointCount>> & measured,
  double tolerance_rad) const
{
  const auto & state = measured.has_value() ? *measured : lift_targets_rad_;
  for (std::size_t i = 0; i < kLiftJointCount; ++i) {
    if (!std::isfinite(state[i]) ||
      std::abs(state[i] - target[i]) > tolerance_rad)
    {
      return false;
    }
  }
  return true;
}

void StairGait::slew_towards(
  const std::array<double, kLiftJointCount> & target,
  double dt_s)
{
  const double maximum_step = parameters_.max_lift_rate_rad_s * dt_s;
  for (std::size_t i = 0; i < kLiftJointCount; ++i) {
    const double bounded_target =
      clamp_symmetric(target[i], parameters_.max_lift_angle_rad);
    const double delta = std::clamp(bounded_target - lift_targets_rad_[i],
                                    -maximum_step, maximum_step);
    lift_targets_rad_[i] += delta;
  }
}

StairCommand StairGait::command(double wheel_speed_rad_s) const
{
  return command_differential(wheel_speed_rad_s, wheel_speed_rad_s);
}

StairCommand StairGait::command_differential(
  double left_wheel_speed_rad_s,
  double right_wheel_speed_rad_s,
  double steer_angle_rad) const
{
  StairCommand result;
  result.lift_positions_rad = lift_targets_rad_;
  result.wheel_speed_rad_s =
    0.5 * (left_wheel_speed_rad_s + right_wheel_speed_rad_s);
  result.left_wheel_speed_rad_s = left_wheel_speed_rad_s;
  result.right_wheel_speed_rad_s = right_wheel_speed_rad_s;
  result.steer_angle_rad = steer_angle_rad;
  result.progress_m = progress_m_;
  result.phase = phase_;
  return result;
}

void StairGait::enter_phase(StairPhase phase)
{
  phase_ = phase;
  phase_elapsed_s_ = 0.0;
}

void StairGait::fault(const std::string & reason)
{
  fault_reason_ = reason;
  current_wheel_cmd_rad_s_ = 0.0;
  enter_phase(StairPhase::Fault);
}

StairCommand StairGait::update_closed_loop(
  double dt_s,
  const std::optional<std::array<double, kLiftJointCount>> & measured_lifts_rad,
  const std::array<ModulePose, kModuleCount> & module_poses_m)
{
  const auto wheels = compute_wheel_centers(module_poses_m, direction_);
  const double dir_sign = direction_ == StairDirection::Up ? 1.0 : -1.0;

  double mean_x = 0.0;
  for (const auto & w : wheels) {
    mean_x += w.x_m;
  }
  mean_x /= static_cast<double>(kModuleCount);

  double forward_vx = 0.0;
  if (has_prev_mean_x_) {
    forward_vx = dir_sign * (mean_x - prev_mean_x_m_) / dt_s;
  }
  prev_mean_x_m_ = mean_x;
  has_prev_mean_x_ = true;

  std::array<double, kRiserCount> nose_x{};
  std::array<double, kRiserCount> step_top_z{};
  double z_acc = 0.0;
  for (std::size_t k = 0; k < kRiserCount; ++k) {
    nose_x[k] = parameters_.stair_start_x_m + parameters_.riser_positions_m[k];
    z_acc += parameters_.riser_heights_m[k];
    step_top_z[k] = z_acc;
  }

  const bool severe_joint_error =
    measured_lifts_rad.has_value() &&
    !target_reached(lift_targets_rad_, measured_lifts_rad,
                    parameters_.pause_for_joint_error_rad);

  std::array<double, kLiftJointCount> target_lifts{};
  double desired_wheel_speed = 0.0;

  if (direction_ == StairDirection::Up) {
    progress_m_ = std::clamp(
      wheels[4].x_m - (parameters_.stair_start_x_m - 0.25),
      0.0, traverse_distance_m());

    if (closed_loop_stage_ == 0) {
      set_closed_loop_stage(1);
    }

    if (closed_loop_stage_ == 1) {
      target_lifts.fill(0.0);
      desired_wheel_speed = parameters_.wheel_speed_rad_s;
      if (wheels[4].x_m >= parameters_.stair_start_x_m - 0.30) {
        set_closed_loop_stage(2);
      }
    } else if (closed_loop_stage_ == 2) {
      const double ml2 = measured_lifts_rad.has_value() ?
        (*measured_lifts_rad)[2] : lift_targets_rad_[2];
      const double ml3 = measured_lifts_rad.has_value() ?
        (*measured_lifts_rad)[3] : lift_targets_rad_[3];
      if (ml3 > -0.60 && ml2 > -0.40 && stage_elapsed_s_ < 0.70) {
        target_lifts = {0.0, 0.0, -0.25, -0.85};
        desired_wheel_speed = 0.0;
      } else {
        target_lifts = {0.0, 0.0, -1.00, -0.10};
        const bool lifted = (ml2 <= -0.80) || (stage_elapsed_s_ >= 1.60);
        desired_wheel_speed = lifted ?
          std::min(parameters_.wheel_speed_rad_s, 2.4) : 0.0;
      }
      if ((wheels[4].x_m >= parameters_.stair_start_x_m + 0.075 &&
        wheels[4].z_m >= 0.21) ||
        wheels[4].x_m >= parameters_.stair_start_x_m + 0.10)
      {
        set_closed_loop_stage(3);
      }
    } else if (closed_loop_stage_ == 3) {
      if (wheels[3].x_m < parameters_.stair_start_x_m - 0.16) {
        target_lifts = {0.0, 0.0, -0.52, 0.52};
        desired_wheel_speed = std::min(parameters_.wheel_speed_rad_s, 2.0);
      } else {
        target_lifts = {0.0, -0.70, 0.20, 0.0};
        const double ml1 = measured_lifts_rad.has_value() ?
          (*measured_lifts_rad)[1] : lift_targets_rad_[1];
        const bool mid_lifted = (ml1 <= -0.50) || (stage_elapsed_s_ >= 2.20);
        desired_wheel_speed = mid_lifted ?
          std::min(parameters_.wheel_speed_rad_s, 2.4) : 0.0;
      }
      if (wheels[3].x_m >= parameters_.stair_start_x_m + 0.025 &&
        wheels[3].z_m >= 0.155)
      {
        set_closed_loop_stage(4);
      }
    } else {
      if (closed_loop_stage_ == 4 && wheels[4].x_m >= nose_x.back()) {
        set_closed_loop_stage(5);
      }

      std::array<double, kModuleCount> theta_des{};
      for (std::size_t i = 0; i < kModuleCount; ++i) {
        const double dz =
          envelope_z_up(wheels[i].x_m + 0.16) -
          envelope_z_up(wheels[i].x_m - 0.08);
        theta_des[i] = -std::atan2(dz, 0.24);
      }
      for (std::size_t j = 0; j < kLiftJointCount; ++j) {
        target_lifts[j] = theta_des[j + 1U] - theta_des[j];
      }

      const double w_enter = smoothstep(
        (wheels[0].x_m - (parameters_.stair_start_x_m - 0.25)) / 0.25);
      const double w_exit = 1.0 - smoothstep(
        (wheels[4].x_m - (nose_x.back() - 0.05)) / 0.25);
      const double arch_w = w_enter * w_exit;
      if (arch_w > 0.01 && parameters_.arch_amplitude_rad > 0.0) {
        arch_wave_time_s_ += dt_s;
        const double phase = kTwoPi * arch_wave_time_s_ / parameters_.arch_period_s;
        const double a = arch_w * parameters_.arch_amplitude_rad *
          0.5 * (1.0 - std::cos(phase));
        target_lifts[0] -= a;
        target_lifts[1] += a;
        target_lifts[2] += a;
        target_lifts[3] -= a;
        if (std::sin(phase) < 0.0) {
          target_lifts[3] -= 0.15 * arch_w;
        }
      }

      int candidate_mod = -1;
      for (int i = static_cast<int>(kModuleCount) - 1; i >= 0; --i) {
        for (std::size_t k = 0; k < kRiserCount; ++k) {
          const double d = nose_x[k] - wheels[i].x_m;
          if (d >= -0.02 && d <= 0.15 &&
            wheels[i].z_m < step_top_z[k] + parameters_.wheel_radius_m - 0.010)
          {
            candidate_mod = i;
            break;
          }
        }
        if (candidate_mod >= 0) {
          break;
        }
      }

      desired_wheel_speed = parameters_.wheel_speed_rad_s;

      if (recovery_remaining_s_ > 0.0) {
        if (recovery_remaining_s_ > 0.5 * parameters_.stall_recovery_duration_s) {
          desired_wheel_speed = -0.6;
        }
        recovery_remaining_s_ = std::max(0.0, recovery_remaining_s_ - dt_s);
        if (recovery_module_idx_ >= 2) {
          const auto idx = static_cast<std::size_t>(recovery_module_idx_);
          target_lifts[idx - 2U] -= 0.42;
          target_lifts[idx - 1U] += 0.18;
        } else if (recovery_module_idx_ == 1) {
          target_lifts[0] -= 0.35;
          target_lifts[1] += 0.25;
        } else if (recovery_module_idx_ == 0) {
          target_lifts[0] += 0.25;
        }
      } else if (candidate_mod >= 1) {
        if (candidate_mod >= 2) {
          const auto idx = static_cast<std::size_t>(candidate_mod);
          target_lifts[idx - 2U] -= 0.35;
          target_lifts[idx - 1U] += 0.15;
          if (candidate_mod < static_cast<int>(kLiftJointCount)) {
            target_lifts[idx] += 0.10;
          }
        } else {
          target_lifts[0] -= 0.28;
          target_lifts[1] += 0.20;
        }
      }

      if (current_wheel_cmd_rad_s_ > 0.5 &&
        forward_vx < parameters_.stall_speed_threshold_m_s)
      {
        stall_accum_s_ += dt_s;
        if (stall_accum_s_ >= parameters_.stall_detect_time_s) {
          stall_accum_s_ = 0.0;
          recovery_remaining_s_ = parameters_.stall_recovery_duration_s;
          int best_mod = candidate_mod;
          if (best_mod < 0) {
            double best_dist = std::numeric_limits<double>::infinity();
            for (int i = static_cast<int>(kModuleCount) - 1; i >= 0; --i) {
              for (std::size_t k = 0; k < kRiserCount; ++k) {
                const double d = nose_x[k] - wheels[i].x_m;
                if (d >= -0.02 && d <= 0.16 && d < best_dist) {
                  best_dist = d;
                  best_mod = i;
                }
              }
            }
          }
          recovery_module_idx_ = best_mod >= 0 ? best_mod : 4;
        }
      } else {
        stall_accum_s_ = 0.0;
      }

      if (measured_lifts_rad.has_value()) {
        for (std::size_t j = 0; j < kLiftJointCount; ++j) {
          const double sag = (*measured_lifts_rad)[j] - lift_targets_rad_[j];
          if (sag > 0.04 && sag < 0.35) {
            target_lifts[j] -= std::min(
              parameters_.max_sag_comp_rad,
              parameters_.sag_gain * (sag - 0.04));
          }
        }
      }

      for (std::size_t j = 0; j < kLiftJointCount; ++j) {
        target_lifts[j] = clamp_symmetric(
          target_lifts[j], parameters_.max_lift_angle_rad);
      }

      if (closed_loop_stage_ == 5 &&
        wheels[0].x_m >= parameters_.stair_top_back_x_m + 0.06 &&
        wheels[0].z_m >= parameters_.upper_floor_z_m + 0.025)
      {
        current_wheel_cmd_rad_s_ = 0.0;
        enter_phase(StairPhase::Level);
        return command(0.0);
      }
    }
  } else {
    progress_m_ = std::clamp(
      parameters_.stair_top_back_x_m - wheels[4].x_m,
      0.0, traverse_distance_m());

    if (closed_loop_stage_ == 0) {
      set_closed_loop_stage(1);
    }

    if (closed_loop_stage_ == 1) {
      target_lifts.fill(0.0);
      for (std::size_t j = 0; j < kLiftJointCount; ++j) {
        if (j == 3U) {
          if (wheels[4].x_m >= 1.21 && wheels[4].x_m <= 1.48) {
            target_lifts[3] = -0.35;
          }
        } else if (wheels[j + 1U].x_m >= 1.22 && wheels[j + 1U].x_m <= 1.46) {
          target_lifts[j] = -0.22;
        }
      }
      desired_wheel_speed = parameters_.descent_wheel_speed_rad_s;
      if (wheels[4].x_m <= 1.18 && wheels[4].z_m >= 1.448) {
        set_closed_loop_stage(2);
      }
    } else if (closed_loop_stage_ == 2) {
      const double h0 = parameters_.riser_heights_m.front();
      const double slope_rad = std::atan(
        (step_top_z.back() - h0) / (nose_x.back() - nose_x.front()));
      std::array<double, kModuleCount> theta_des{};
      for (std::size_t i = 0; i < 4U; ++i) {
        theta_des[i] = theta_down_at_x(
          wheels[i].x_m, nose_x.front(), nose_x.back(), slope_rad);
      }
      theta_des[4] = std::min(
        theta_down_at_x(wheels[4].x_m, nose_x.front(), nose_x.back(), slope_rad),
        parameters_.max_head_down_pitch_rad);
      for (std::size_t j = 0; j < kLiftJointCount; ++j) {
        double angle = theta_des[j + 1U] - theta_des[j];
        if (j < 3U && wheels[j + 1U].x_m >= 1.22 && wheels[j + 1U].x_m <= 1.46) {
          angle = std::min(angle, -0.20);
        }
        target_lifts[j] = angle;
      }
      desired_wheel_speed = parameters_.descent_wheel_speed_rad_s;
      if (recovery_remaining_s_ > 0.0) {
        recovery_remaining_s_ = std::max(0.0, recovery_remaining_s_ - dt_s);
        const double wiggle = 0.15 * std::sin(kTwoPi * recovery_remaining_s_);
        target_lifts[0] += wiggle;
        target_lifts[1] -= wiggle;
        target_lifts[2] += wiggle;
        target_lifts[3] -= wiggle;
      }
      if (current_wheel_cmd_rad_s_ > 0.5 &&
        forward_vx < parameters_.stall_speed_threshold_m_s)
      {
        stall_accum_s_ += dt_s;
        if (stall_accum_s_ >= parameters_.stall_detect_time_s) {
          stall_accum_s_ = 0.0;
          recovery_remaining_s_ = parameters_.stall_recovery_duration_s;
          recovery_module_idx_ = 3;
        }
      } else {
        stall_accum_s_ = 0.0;
      }
      if ((wheels[3].x_m <= 0.78 && wheels[4].z_m <= 1.35) ||
        wheels[3].x_m <= 0.74)
      {
        set_closed_loop_stage(3);
      }
    } else {
      if (closed_loop_stage_ == 3 &&
        wheels[4].x_m <= parameters_.stair_start_x_m + 0.05)
      {
        set_closed_loop_stage(4);
      }

      const double h0 = parameters_.riser_heights_m.front();
      const double slope_rad = std::atan(
        (step_top_z.back() - h0) / (nose_x.back() - nose_x.front()));
      std::array<double, kModuleCount> theta_des{};
      for (std::size_t i = 0; i < 4U; ++i) {
        theta_des[i] = theta_down_at_x(
          wheels[i].x_m, nose_x.front(), nose_x.back(), slope_rad);
      }
      theta_des[4] = std::min(
        theta_down_at_x(wheels[4].x_m, nose_x.front(), nose_x.back(), slope_rad),
        parameters_.max_head_down_pitch_rad);
      for (std::size_t j = 0; j < kLiftJointCount; ++j) {
        double angle = theta_des[j + 1U] - theta_des[j];
        if (j < 3U && wheels[j + 1U].x_m >= 1.22 && wheels[j + 1U].x_m <= 1.46) {
          angle = std::min(angle, -0.20);
        }
        target_lifts[j] = angle;
      }

      const double w_enter = smoothstep((0.75 - wheels[4].x_m) / 0.25);
      const double w_exit = 1.0 - smoothstep(
        (parameters_.stair_start_x_m + 0.15 - wheels[0].x_m) / 0.25);
      const double arch_w = w_enter * w_exit;
      if (arch_w > 0.01 && parameters_.descent_arch_amplitude_rad > 0.0) {
        arch_wave_time_s_ += dt_s;
        const double phase = kTwoPi * arch_wave_time_s_ / parameters_.arch_period_s;
        const double a = arch_w * parameters_.descent_arch_amplitude_rad *
          0.5 * (1.0 - std::cos(phase));
        target_lifts[0] -= a;
        target_lifts[1] += a;
        target_lifts[2] += a;
        target_lifts[3] -= a;
      }

      desired_wheel_speed = parameters_.descent_wheel_speed_rad_s;

      if (recovery_remaining_s_ > 0.0) {
        recovery_remaining_s_ = std::max(0.0, recovery_remaining_s_ - dt_s);
        const double wiggle = 0.15 * std::sin(kTwoPi * recovery_remaining_s_);
        target_lifts[0] += wiggle;
        target_lifts[1] -= wiggle;
        target_lifts[2] += wiggle;
        target_lifts[3] -= wiggle;
      }

      if (current_wheel_cmd_rad_s_ > 0.5 &&
        forward_vx < parameters_.stall_speed_threshold_m_s)
      {
        stall_accum_s_ += dt_s;
        if (stall_accum_s_ >= parameters_.stall_detect_time_s) {
          stall_accum_s_ = 0.0;
          recovery_remaining_s_ = parameters_.stall_recovery_duration_s;
          int best_mod = 4;
          double best_dist = std::numeric_limits<double>::infinity();
          for (int i = static_cast<int>(kModuleCount) - 1; i >= 1; --i) {
            for (std::size_t k = 0; k < kRiserCount; ++k) {
              const double d = std::abs(wheels[i].x_m - nose_x[k]);
              if (d < best_dist) {
                best_dist = d;
                best_mod = i;
              }
            }
          }
          recovery_module_idx_ = best_mod;
        }
      } else {
        stall_accum_s_ = 0.0;
      }

      for (std::size_t j = 0; j < kLiftJointCount; ++j) {
        target_lifts[j] = clamp_symmetric(
          target_lifts[j], parameters_.max_lift_angle_rad);
      }

      if (closed_loop_stage_ == 4 &&
        wheels[0].x_m <= parameters_.stair_start_x_m - 0.08 &&
        wheels[0].z_m <= 0.070)
      {
        current_wheel_cmd_rad_s_ = 0.0;
        enter_phase(StairPhase::Level);
        return command(0.0);
      }
    }
  }

  slew_towards(target_lifts, dt_s);
  if (severe_joint_error) {
    desired_wheel_speed = 0.0;
  }
  const double ramped_speed = ramp_wheel_speed(desired_wheel_speed, dt_s);
  return apply_lane_tracking(ramped_speed, dir_sign, module_poses_m);
}

StairCommand
StairGait::update(
  double dt_s, std::optional<double> forward_distance_delta_m,
  const std::optional<std::array<double, kLiftJointCount>>
  & measured_lifts_rad,
  const std::optional<std::array<ModulePose, kModuleCount>>
  & module_poses_m,
  const std::optional<std::array<double, 2>>
  & end_rolls_deg)
{
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    return command(0.0);
  }
  dt_s = std::min(dt_s, kMaximumTimerStepS);

  if (phase_ == StairPhase::Idle || phase_ == StairPhase::Complete ||
    phase_ == StairPhase::Fault)
  {
    return command(0.0);
  }

  phase_elapsed_s_ += dt_s;
  sequence_elapsed_s_ += dt_s;
  stage_elapsed_s_ += dt_s;
  if (sequence_elapsed_s_ > parameters_.sequence_timeout_s) {
    fault("stair sequence timed out");
    return command(0.0);
  }

  if (phase_ == StairPhase::Traverse && end_rolls_deg.has_value()) {
    const double r0 = (*end_rolls_deg)[0];
    const double r4 = (*end_rolls_deg)[1];
    if ((std::isfinite(r0) && std::abs(r0) > parameters_.max_roll_deg) ||
      (std::isfinite(r4) && std::abs(r4) > parameters_.max_roll_deg))
    {
      roll_fault_accum_s_ += dt_s;
      if (roll_fault_accum_s_ >= parameters_.roll_fault_time_s) {
        fault("excessive body roll detected");
        return command(0.0);
      }
    } else {
      roll_fault_accum_s_ = 0.0;
    }
  }

  if (phase_ == StairPhase::Prepare) {
    current_wheel_cmd_rad_s_ = 0.0;
    slew_towards(prepare_goal_rad_, dt_s);
    if (phase_elapsed_s_ >= parameters_.prepare_duration_s &&
      target_reached(prepare_goal_rad_, measured_lifts_rad,
                       parameters_.joint_tolerance_rad))
    {
      enter_phase(StairPhase::Traverse);
    } else if (phase_elapsed_s_ > parameters_.prepare_timeout_s) {
      fault("lift joints did not reach the stair entry posture");
    }
    return command(0.0);
  }

  if (phase_ == StairPhase::Traverse) {
    if (module_poses_m.has_value() && finite_poses(*module_poses_m)) {
      return update_closed_loop(dt_s, measured_lifts_rad, *module_poses_m);
    }

    set_closed_loop_stage(0);
    const auto target = profile(progress_m_, direction_);
    slew_towards(target, dt_s);

    const bool joints_ready =
      target_reached(lift_targets_rad_, measured_lifts_rad,
                       parameters_.pause_for_joint_error_rad);
    const double base_speed =
      direction_ == StairDirection::Up ?
      parameters_.wheel_speed_rad_s :
      parameters_.descent_wheel_speed_rad_s;
    double wheel_speed = joints_ready ?
      ramp_wheel_speed(0.5 * base_speed, dt_s) :
      ramp_wheel_speed(0.0, dt_s);
    if (joints_ready) {
      double distance_delta = 0.0;
      if (forward_distance_delta_m.has_value() &&
        std::isfinite(*forward_distance_delta_m))
      {
        distance_delta = *forward_distance_delta_m;
      } else {
        distance_delta = wheel_speed *
          parameters_.wheel_radius_m *
          parameters_.nominal_drive_efficiency * dt_s;
      }
      const double maximum_plausible_delta = base_speed *
        parameters_.wheel_radius_m * dt_s * 2.0;
      distance_delta = std::clamp(distance_delta, -maximum_plausible_delta,
                                  maximum_plausible_delta);
      progress_m_ =
        std::clamp(progress_m_ + distance_delta, 0.0, traverse_distance_m());
    }

    if (progress_m_ + 1e-9 >= traverse_distance_m()) {
      current_wheel_cmd_rad_s_ = 0.0;
      enter_phase(StairPhase::Level);
      wheel_speed = 0.0;
    }
    return command(wheel_speed);
  }

  if (phase_ == StairPhase::Level) {
    current_wheel_cmd_rad_s_ = 0.0;
    const std::array<double, kLiftJointCount> level{};
    slew_towards(level, dt_s);
    if (phase_elapsed_s_ >= parameters_.level_duration_s &&
      target_reached(level, measured_lifts_rad,
                       parameters_.joint_tolerance_rad))
    {
      lift_targets_rad_ = level;
      enter_phase(StairPhase::Complete);
    } else if (phase_elapsed_s_ > parameters_.level_timeout_s) {
      fault("lift joints did not return to the level posture");
    }
    return command(0.0);
  }

  return command(0.0);
}

double StairGait::traverse_distance_m() const
{
  const double body_span_m =
    static_cast<double>(kModuleCount - 1U) * parameters_.module_pitch_m;
  return body_span_m + parameters_.stair_run_m + parameters_.clearance_m;
}

bool StairGait::is_running() const
{
  return phase_ == StairPhase::Prepare || phase_ == StairPhase::Traverse ||
         phase_ == StairPhase::Level;
}

bool StairGait::blocks_manual_control() const
{
  return is_running() || phase_ == StairPhase::Fault;
}

const char * StairGait::closed_loop_stage_name() const
{
  if (closed_loop_stage_ == 0) {
    return "open_loop";
  }
  if (direction_ == StairDirection::Up) {
    switch (closed_loop_stage_) {
      case 1:
        return "UP_approach";
      case 2:
        return "UP_step1_lift";
      case 3:
        return "UP_step1_plant";
      case 4:
        return "UP_climb_wave";
      case 5:
        return "UP_top_out";
      default:
        return "open_loop";
    }
  }
  switch (closed_loop_stage_) {
    case 1:
      return "DOWN_approach_17mm";
    case 2:
      return "DOWN_step9_drop";
    case 3:
      return "DOWN_descend_wave";
    case 4:
      return "DOWN_exit_bottom";
    default:
      return "open_loop";
  }
}

const char * StairGait::phase_name(StairPhase phase)
{
  switch (phase) {
    case StairPhase::Idle:
      return "idle";
    case StairPhase::Prepare:
      return "prepare";
    case StairPhase::Traverse:
      return "traverse";
    case StairPhase::Level:
      return "level";
    case StairPhase::Complete:
      return "complete";
    case StairPhase::Fault:
      return "fault";
  }
  return "unknown";
}

const char * StairGait::direction_name(StairDirection direction)
{
  return direction == StairDirection::Up ? "up" : "down";
}

} // namespace snake_teleop
