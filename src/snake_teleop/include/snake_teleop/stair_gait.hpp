#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>

namespace snake_teleop
{

constexpr std::size_t kLiftJointCount = 4;
constexpr std::size_t kModuleCount = kLiftJointCount + 1;

enum class StairDirection { Up, Down };

enum class StairPhase { Idle, Prepare, Traverse, Level, Complete, Fault };

struct StairGaitParameters
{
  // Geometry measured from snake_description/meshes/field.stl after applying
  // the world.sdf scale and rotation.  Values are relative to the bottom of
  // the narrow central stair lane.
  std::array<double, 5> riser_positions_m{0.110, 0.285, 0.952, 1.082, 1.221};
  std::array<double, 5> riser_heights_m{0.166, 0.359, 0.285, 0.288, 0.285};
  double stair_run_m = 1.260;
  double module_pitch_m = 0.325;
  double riser_blend_m = 0.320;
  double clearance_m = 0.250;

  double max_body_pitch_rad = 1.20;
  double max_lift_angle_rad = 1.20;
  double max_lift_rate_rad_s = 0.80;
  // Lift joints are ordered tail-to-head; only the front-most joints may move.
  std::size_t active_lift_count = kLiftJointCount;
  double wheel_speed_rad_s = 3.0;
  double wheel_radius_m = 0.060;
  double nominal_drive_efficiency = 0.75;

  double prepare_duration_s = 1.50;
  double prepare_timeout_s = 4.00;
  double level_duration_s = 1.50;
  double level_timeout_s = 4.00;
  double sequence_timeout_s = 45.0;
  double joint_tolerance_rad = 0.10;
  double pause_for_joint_error_rad = 0.30;
};

struct StairCommand
{
  std::array<double, kLiftJointCount> lift_positions_rad{};
  double wheel_speed_rad_s = 0.0;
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
    & measured_lifts_rad = std::nullopt);

  std::array<double, kLiftJointCount> profile(
    double progress_m,
    StairDirection direction) const;

  double traverse_distance_m() const;
  StairPhase phase() const {return phase_;}
  StairDirection direction() const {return direction_;}
  double progress_m() const {return progress_m_;}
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
  std::string fault_reason_;
};

} // namespace snake_teleop
