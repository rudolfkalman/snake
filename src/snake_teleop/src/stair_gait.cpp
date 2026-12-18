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

double clamp_symmetric(double value, double limit)
{
  return std::clamp(value, -limit, limit);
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
    !(parameters_.nominal_drive_efficiency > 0.0))
  {
    return reject("stair drive speed and efficiency must be positive");
  }
  if (!(parameters_.prepare_duration_s >= 0.0) ||
    !(parameters_.prepare_timeout_s >= parameters_.prepare_duration_s) ||
    !(parameters_.level_duration_s >= 0.0) ||
    !(parameters_.level_timeout_s >= parameters_.level_duration_s) ||
    !(parameters_.sequence_timeout_s > 0.0))
  {
    return reject("stair phase durations are inconsistent");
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
  fault_reason_.clear();
  for (std::size_t i = 0; i < kLiftJointCount; ++i) {
    lift_targets_rad_[i] =
      clamp_symmetric(current_lifts_rad[i], parameters_.max_lift_angle_rad);
  }
  prepare_goal_rad_ = profile(0.0, direction_);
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
    const double window_start = position - parameters_.riser_blend_m * 0.5;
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
  StairCommand result;
  result.lift_positions_rad = lift_targets_rad_;
  result.wheel_speed_rad_s = wheel_speed_rad_s;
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
  enter_phase(StairPhase::Fault);
}

StairCommand
StairGait::update(
  double dt_s, std::optional<double> forward_distance_delta_m,
  const std::optional<std::array<double, kLiftJointCount>>
  & measured_lifts_rad)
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
  if (sequence_elapsed_s_ > parameters_.sequence_timeout_s) {
    fault("stair sequence timed out");
    return command(0.0);
  }

  if (phase_ == StairPhase::Prepare) {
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
    const auto target = profile(progress_m_, direction_);
    slew_towards(target, dt_s);

    const bool joints_ready =
      target_reached(lift_targets_rad_, measured_lifts_rad,
                       parameters_.pause_for_joint_error_rad);
    double wheel_speed = joints_ready ? parameters_.wheel_speed_rad_s : 0.0;
    if (joints_ready) {
      double distance_delta = 0.0;
      if (forward_distance_delta_m.has_value() &&
        std::isfinite(*forward_distance_delta_m))
      {
        distance_delta = *forward_distance_delta_m;
      } else {
        distance_delta = parameters_.wheel_speed_rad_s *
          parameters_.wheel_radius_m *
          parameters_.nominal_drive_efficiency * dt_s;
      }
      const double maximum_plausible_delta = parameters_.wheel_speed_rad_s *
        parameters_.wheel_radius_m * dt_s *
        2.0;
      distance_delta = std::clamp(distance_delta, -maximum_plausible_delta,
                                  maximum_plausible_delta);
      progress_m_ =
        std::clamp(progress_m_ + distance_delta, 0.0, traverse_distance_m());
    }

    if (progress_m_ + 1e-9 >= traverse_distance_m()) {
      enter_phase(StairPhase::Level);
      wheel_speed = 0.0;
    }
    return command(wheel_speed);
  }

  if (phase_ == StairPhase::Level) {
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
