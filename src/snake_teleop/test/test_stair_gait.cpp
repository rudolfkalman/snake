#include "snake_teleop/stair_gait.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>

namespace
{

using snake_teleop::kLiftJointCount;
using snake_teleop::kModuleCount;
using snake_teleop::kRiserCount;
using snake_teleop::ModulePose;
using snake_teleop::StairCommand;
using snake_teleop::StairDirection;
using snake_teleop::StairGait;
using snake_teleop::StairGaitParameters;
using snake_teleop::StairPhase;

void require(bool condition, const std::string & message)
{
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

double maximum_absolute(const std::array<double, kLiftJointCount> & values)
{
  double result = 0.0;
  for (double value : values) {
    result = std::max(result, std::abs(value));
  }
  return result;
}

double stair_height_at_x(double x_m)
{
  constexpr double kStartX = -1.232025;
  constexpr double kTread = 0.277128;
  constexpr double kTopBackX = 1.260000;
  if (x_m < kStartX) {
    return 0.0;
  }
  if (x_m >= kTopBackX) {
    return 1.400;
  }
  double z = 0.137;
  for (int k = 0; k < 8; ++k) {
    if (x_m < kStartX + (k + 1) * kTread) {
      return z;
    }
    z += 0.160;
  }
  return 1.417;
}

std::array<ModulePose, kModuleCount> make_poses_along_stairs(
  double x_tail_m,
  double y_center_m,
  StairDirection dir,
  double advance_m)
{
  std::array<ModulePose, kModuleCount> poses{};
  const double sign = (dir == StairDirection::Up) ? 1.0 : -1.0;
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const double x = x_tail_m + sign * (advance_m + 0.3125 * static_cast<double>(i));
    const double y = y_center_m;
    const double z = stair_height_at_x(x) + 0.040;
    poses[i] = {x, y, z};
  }
  return poses;
}

void test_geometry_matches_5_modules_and_9_steps()
{
  StairGait gait;
  const auto & params = gait.parameters();
  require(kLiftJointCount == 4U, "expected 4 lift joints for 5-module robot");
  require(kModuleCount == 5U, "expected 5 wheeled modules");
  require(kRiserCount == 9U, "expected 9 stair risers");
  require(params.riser_positions_m.size() == 9U,
          "expected 9 riser positions");
  require(params.riser_heights_m.size() == 9U,
          "expected 9 riser heights");
  require(std::abs(params.stair_run_m - 2.492025) < 1e-9,
          "stair_run_m must match 9-step 30-deg geometry");
  require(std::abs(params.module_pitch_m - 0.3125) < 1e-9,
          "module_pitch_m must match 312.5 mm STEP spacing");
  require(std::abs(params.wheel_radius_m - 0.040) < 1e-9,
          "wheel_radius_m must match 40 mm STEP tire radius");
  const double expected_traverse =
    4.0 * params.module_pitch_m + params.stair_run_m + params.clearance_m;
  require(std::abs(gait.traverse_distance_m() - expected_traverse) < 1e-9,
          "traverse_distance_m did not match 5-module span + 9-step run + clearance");
}

void test_profiles_are_bounded_and_directional()
{
  StairGait gait;
  const auto up = gait.profile(0.0, StairDirection::Up);
  // In the 9-step geometry, Step 9 has a 0.275 m tread before the first drop-off.
  const auto down = gait.profile(0.275, StairDirection::Down);

  require(up.back() < 0.0,
          "up profile must raise the head with a negative final lift");
  require(down.back() > 0.0,
          "down profile must lower the head with a positive final lift at first drop-off");
  require(maximum_absolute(up) <= gait.parameters().max_lift_angle_rad + 1e-12,
          "up profile exceeded the lift limit");
  require(maximum_absolute(down) <=
              gait.parameters().max_lift_angle_rad + 1e-12,
          "down profile exceeded the lift limit");

  // Sweep the full traverse for both directions to verify boundedness,
  // finiteness, and flat exit posture.
  const double total = gait.traverse_distance_m();
  for (const StairDirection dir : {StairDirection::Up, StairDirection::Down}) {
    bool saw_nonzero = false;
    for (int step = 0; step <= 100; ++step) {
      const double progress = total * static_cast<double>(step) / 100.0;
      const auto lifts = gait.profile(progress, dir);
      for (double angle : lifts) {
        require(std::isfinite(angle), "profile produced a non-finite angle");
      }
      require(maximum_absolute(lifts) <=
                  gait.parameters().max_lift_angle_rad + 1e-12,
              "profile sweep exceeded max_lift_angle_rad");
      if (maximum_absolute(lifts) > 0.05) {
        saw_nonzero = true;
      }
    }
    require(saw_nonzero, "profile sweep stayed flat across the 9-step stair");
    const auto end_profile = gait.profile(total, dir);
    require(maximum_absolute(end_profile) < 1e-12,
            "profile did not return to level at the end of traverse");
  }
}

void test_prepare_traverse_level_complete()
{
  // Open-loop fallback when TF poses are unavailable
  for (const StairDirection dir : {StairDirection::Up, StairDirection::Down}) {
    StairGaitParameters parameters;
    parameters.max_lift_rate_rad_s = 10.0;
    parameters.prepare_duration_s = 0.1;
    parameters.prepare_timeout_s = 0.5;
    parameters.level_duration_s = 0.1;
    parameters.level_timeout_s = 0.5;
    parameters.sequence_timeout_s = 30.0;
    StairGait gait(parameters);

    std::string error;
    require(gait.start(dir, {}, &error),
            "could not start stair sequence: " + error);

    StairCommand command;
    for (int i = 0; i < 10 && gait.phase() == StairPhase::Prepare; ++i) {
      command = gait.update(
        0.1, std::nullopt, command.lift_positions_rad, std::nullopt);
    }
    require(gait.phase() == StairPhase::Traverse,
            "prepare phase did not enter traverse");

    int guard = 0;
    while (gait.phase() == StairPhase::Traverse && guard++ < 500) {
      const auto measured = gait.profile(gait.progress_m(), dir);
      command = gait.update(0.05, 0.25, measured, std::nullopt);
    }
    require(gait.phase() == StairPhase::Level,
            "traverse phase did not enter level");
    require(command.wheel_speed_rad_s == 0.0,
            "wheels were not stopped on entry to level");

    const std::array<double, kLiftJointCount> level{};
    for (int i = 0; i < 10 && gait.phase() == StairPhase::Level; ++i) {
      command = gait.update(0.1, 0.0, level, std::nullopt);
    }
    require(gait.phase() == StairPhase::Complete, "level phase did not complete");
    require(maximum_absolute(command.lift_positions_rad) < 1e-12,
            "completed gait did not command a level body");
  }
}

void test_joint_error_pauses_drive()
{
  StairGaitParameters parameters;
  parameters.max_lift_rate_rad_s = 10.0;
  parameters.prepare_duration_s = 0.0;
  parameters.prepare_timeout_s = 0.5;
  parameters.pause_for_joint_error_rad = 0.75;
  StairGait gait(parameters);
  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Up, zero), "could not start gait");
  gait.update(0.1, 0.0, zero);
  require(gait.phase() == StairPhase::Traverse, "gait did not leave prepare");

  const auto poses = make_poses_along_stairs(-2.68, 0.223, StairDirection::Up, 0.0);

  // Moderate gravity sag (0.20 rad < 0.75 rad) must NOT stop the wheels.
  std::array<double, kLiftJointCount> moderate_sag{0.20, 0.0, 0.0, 0.0};
  const auto cmd_cont = gait.update(0.05, 0.0, moderate_sag, poses);
  require(cmd_cont.wheel_speed_rad_s > 0.0,
          "moderate joint error should not pause drive in closed-loop");

  // Severe joint error (0.85 rad > 0.75 rad) must pause / decelerate the wheels.
  std::array<double, kLiftJointCount> severe_err{};
  severe_err.fill(0.85);
  StairCommand cmd_pause;
  for (int i = 0; i < 10; ++i) {
    cmd_pause = gait.update(0.05, 0.0, severe_err, poses);
  }
  require(cmd_pause.wheel_speed_rad_s < 1e-6,
          "severe joint tracking error did not stop the wheels");
}

void test_stall_times_out_and_cancel_recovers()
{
  StairGaitParameters parameters;
  parameters.max_lift_rate_rad_s = 10.0;
  parameters.prepare_duration_s = 0.0;
  parameters.prepare_timeout_s = 0.2;
  parameters.sequence_timeout_s = 0.35;
  StairGait gait(parameters);
  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Up, zero), "could not start gait");
  gait.update(0.1, 0.0, zero);
  for (int i = 0; i < 5 && !gait.has_fault(); ++i) {
    gait.update(0.1, 0.0, zero);
  }
  require(gait.has_fault(), "stalled gait did not time out");
  require(gait.blocks_manual_control(),
          "fault did not block accidental manual takeover");

  gait.cancel(zero);
  require(gait.phase() == StairPhase::Idle, "cancel did not clear the fault");
  require(!gait.blocks_manual_control(),
          "cancel did not restore manual control");
}

void test_slew_rate_is_limited()
{
  StairGaitParameters parameters;
  parameters.max_lift_rate_rad_s = 0.2;
  parameters.prepare_duration_s = 0.0;
  parameters.prepare_timeout_s = 0.5;
  parameters.pause_for_joint_error_rad = 1.2;
  StairGait gait(parameters);
  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Up, zero), "could not start ascent");
  gait.update(0.05, std::nullopt, zero);
  require(gait.phase() == StairPhase::Traverse, "did not enter traverse");

  // Place head before Stage 2 trigger (wx4 < -1.532) so UP_approach runs first.
  const auto poses = make_poses_along_stairs(-2.90, 0.223, StairDirection::Up, 0.0);
  const auto cmd1 = gait.update(0.05, std::nullopt, zero, poses);
  require(gait.closed_loop_stage() == 1U, "expected UP_approach initially");
  (void)cmd1;

  // Advance into Stage 2 trigger (wx4 >= -1.532): subphase 2a curls lift3 + lift2 while stopped.
  const auto poses_s2 = make_poses_along_stairs(-2.90, 0.223, StairDirection::Up, 0.15);
  gait.update(0.05, std::nullopt, zero, poses_s2);
  require(gait.closed_loop_stage() == 2U, "expected UP_step1_lift");
  const auto cmd2 = gait.update(0.1, std::nullopt, zero, poses_s2);
  const double max_angle = maximum_absolute(cmd2.lift_positions_rad);
  require(max_angle > 0.0,
          "lift target did not move toward non-zero UP_step1_lift 2a posture");
  require(max_angle <= 0.0200001,
          "lift target exceeded the configured slew rate");
  require(cmd2.wheel_speed_rad_s <= 1e-6,
          "UP_step1_lift subphase 2a must hold wheels stopped");

  // Subphase 2b (ml3 <= -0.60, ml2 = 0.0): lift2 drives toward -1.00 while still stopped.
  const std::array<double, kLiftJointCount> curled{0.0, 0.0, 0.0, -0.65};
  const auto cmd2b = gait.update(0.1, std::nullopt, curled, poses_s2);
  require(cmd2b.lift_positions_rad[2] < cmd2.lift_positions_rad[2],
          "UP_step1_lift subphase 2b did not drive lift2 negative");
  require(cmd2b.wheel_speed_rad_s <= 1e-6,
          "UP_step1_lift subphase 2b must hold wheels stopped until ml2 <= -0.80");

  // Once lift2 reaches -0.85 rad, drive resumes.
  const std::array<double, kLiftJointCount> lifted{0.0, 0.0, -0.85, -0.10};
  const auto cmd3 = gait.update(0.1, std::nullopt, lifted, poses_s2);
  require(cmd3.wheel_speed_rad_s > 0.0,
          "UP_step1_lift did not resume drive after ml2 <= -0.80");
}

void test_closed_loop_up_completes_v2_multijoint()
{
  StairGaitParameters parameters;
  parameters.prepare_duration_s = 0.1;
  parameters.prepare_timeout_s = 0.5;
  parameters.level_duration_s = 0.1;
  parameters.level_timeout_s = 0.5;
  parameters.sequence_timeout_s = 90.0;
  StairGait gait(parameters);

  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Up, zero), "failed to start up gait");
  StairCommand cmd;
  for (int i = 0; i < 5 && gait.phase() == StairPhase::Prepare; ++i) {
    cmd = gait.update(0.05, 0.0, zero);
  }
  require(gait.phase() == StairPhase::Traverse, "up gait did not enter traverse");

  bool saw_stages[6]{};
  double min_s2_lift2 = 0.0;
  double min_s3_lift1 = 0.0;
  double max_s4_arch_diff = 0.0;
  bool has_s4_ref = false;
  std::array<double, kLiftJointCount> s4_first_cmd{};
  double advance_m = 0.0;
  const double dt = 0.05;
  for (int step = 0; step < 2000 && gait.phase() == StairPhase::Traverse; ++step) {
    const auto poses = make_poses_along_stairs(-2.90, 0.223, StairDirection::Up, advance_m);
    cmd = gait.update(dt, std::nullopt, cmd.lift_positions_rad, poses,
        std::array<double, 2>{0.0, 0.0});
    require(maximum_absolute(cmd.lift_positions_rad) <=
        parameters.max_lift_angle_rad + 1e-9,
        "upward command exceeded max_lift_angle_rad");
    const auto stage = gait.closed_loop_stage();
    if (stage <= 5U) {
      saw_stages[stage] = true;
    }
    if (stage == 2U) {
      min_s2_lift2 = std::min(min_s2_lift2, cmd.lift_positions_rad[2]);
    } else if (stage == 3U) {
      min_s3_lift1 = std::min(min_s3_lift1, cmd.lift_positions_rad[1]);
    } else if (stage == 4U) {
      if (!has_s4_ref) {
        s4_first_cmd = cmd.lift_positions_rad;
        has_s4_ref = true;
      } else {
        for (std::size_t j = 0; j < kLiftJointCount; ++j) {
          max_s4_arch_diff = std::max(
            max_s4_arch_diff,
            std::abs(cmd.lift_positions_rad[j] - s4_first_cmd[j]));
        }
      }
    }
    advance_m += cmd.wheel_speed_rad_s * parameters.wheel_radius_m * 0.85 * dt;
  }

  require(min_s2_lift2 <= -0.75,
          "Stage 2 did not engage coordinated lift2 <= -0.75 rad");
  require(min_s3_lift1 <= -0.50,
          "Stage 3 did not engage coordinated lift1 <= -0.50 rad");
  require(max_s4_arch_diff > 0.20,
          "Stage 4 did not modulate joints with peristaltic arch wave");
  require(gait.phase() == StairPhase::Level, "closed-loop up did not reach Level");
  require(saw_stages[1] && saw_stages[2] && saw_stages[3] && saw_stages[4] && saw_stages[5],
          "closed-loop up did not visit all 5 expected stages");

  for (int i = 0; i < 30 && gait.phase() == StairPhase::Level; ++i) {
    cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad);
  }
  require(gait.phase() == StairPhase::Complete, "closed-loop up did not complete");
}

void test_closed_loop_down_handles_17mm_and_completes()
{
  StairGaitParameters parameters;
  parameters.prepare_duration_s = 0.1;
  parameters.prepare_timeout_s = 0.5;
  parameters.level_duration_s = 0.1;
  parameters.level_timeout_s = 0.5;
  parameters.sequence_timeout_s = 90.0;
  StairGait gait(parameters);

  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Down, zero), "failed to start down gait");
  StairCommand cmd;
  for (int i = 0; i < 5 && gait.phase() == StairPhase::Prepare; ++i) {
    cmd = gait.update(0.05, 0.0, zero);
  }
  require(gait.phase() == StairPhase::Traverse, "down gait did not enter traverse");

  bool saw_stages[5]{};
  bool checked_17mm = false;
  double min_17mm_lift3 = 0.0;
  bool checked_stage2_before_nose = false;
  bool checked_straight_glide = false;
  bool checked_bottom_flare = false;
  double advance_m = 0.0;
  const double dt = 0.05;
  for (int step = 0; step < 2000 && gait.phase() == StairPhase::Traverse; ++step) {
    const auto poses = make_poses_along_stairs(2.85, 0.223, StairDirection::Down, advance_m);
    cmd = gait.update(dt, std::nullopt, cmd.lift_positions_rad, poses,
        std::array<double, 2>{0.0, 0.0});
    const auto stage = gait.closed_loop_stage();
    if (stage <= 4U) {
      saw_stages[stage] = true;
    }
    const double wx4 = poses[4].x_m;
    if (stage == 1U && wx4 >= 1.21 && wx4 <= 1.48) {
      checked_17mm = true;
      min_17mm_lift3 = std::min(min_17mm_lift3, cmd.lift_positions_rad[3]);
      require(cmd.lift_positions_rad[3] <= 1e-6,
              "head lift should not pitch down before clearing 17mm step");
    }
    if (stage == 2U && wx4 > 0.97) {
      checked_stage2_before_nose = true;
      require(cmd.lift_positions_rad[3] <= 1e-6,
              "DOWN_step9_drop pitched lift3 down before nose8");
    }
    if (stage == 3U && poses[0].x_m <= 0.75 && wx4 >= -0.90) {
      checked_straight_glide = true;
      for (std::size_t j = 0; j < kLiftJointCount; ++j) {
        require(std::abs(cmd.lift_positions_rad[j]) <= 0.05,
                "expected straight-glide (lift ~ 0) along mid stairs");
      }
    }
    if ((stage == 3U || stage == 4U) && wx4 >= -1.25 && wx4 <= -1.10) {
      checked_bottom_flare = true;
      require(cmd.lift_positions_rad[3] <= -0.20,
              "expected bottom flare on lift3 near ground");
    }
    advance_m += cmd.wheel_speed_rad_s * parameters.wheel_radius_m * 0.85 * dt;
  }

  require(checked_17mm && min_17mm_lift3 <= -0.25,
          "did not observe >=0.25 rad head lift in 17mm crossing zone");
  require(checked_stage2_before_nose,
          "did not verify head stayed flat before nose8 in DOWN_step9_drop");
  require(checked_straight_glide,
          "did not verify straight-glide along mid stairs");
  require(checked_bottom_flare,
          "did not verify bottom flare on lift3 near ground");
  require(gait.phase() == StairPhase::Level, "closed-loop down did not reach Level");
  require(saw_stages[1] && saw_stages[2] && saw_stages[3] && saw_stages[4],
          "closed-loop down did not visit all 4 expected stages");

  for (int i = 0; i < 30 && gait.phase() == StairPhase::Level; ++i) {
    cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad);
  }
  require(gait.phase() == StairPhase::Complete, "closed-loop down did not complete");
}

void test_lane_tracking_differential_signs()
{
  StairGaitParameters parameters;
  parameters.prepare_duration_s = 0.0;
  parameters.prepare_timeout_s = 0.2;
  const std::array<double, kLiftJointCount> zero{};

  // Upward: y < 0.223 (shifted right) -> turn left (w_l < w_r, steer > 0)
  {
    StairGait gait(parameters);
    require(gait.start(StairDirection::Up, zero), "start up");
    gait.update(0.05, 0.0, zero);
    const auto poses_right = make_poses_along_stairs(-2.95, 0.18, StairDirection::Up, 0.0);
    const auto cmd_l = gait.update(0.1, 0.0, zero, poses_right);
    require(cmd_l.left_wheel_speed_rad_s < cmd_l.right_wheel_speed_rad_s,
            "upward right-offset must steer left (w_l < w_r)");
    require(cmd_l.steer_angle_rad > 0.0 &&
            cmd_l.steer_angle_rad <= parameters.max_stair_steer_rad + 1e-9,
            "upward right-offset must command bounded positive steer");

    const auto poses_left = make_poses_along_stairs(-2.95, 0.26, StairDirection::Up, 0.0);
    const auto cmd_r = gait.update(0.1, 0.0, zero, poses_left);
    require(cmd_r.left_wheel_speed_rad_s > cmd_r.right_wheel_speed_rad_s,
            "upward left-offset must steer right (w_l > w_r)");
    require(cmd_r.steer_angle_rad < 0.0 &&
            std::abs(cmd_r.steer_angle_rad) <= parameters.max_stair_steer_rad + 1e-9,
            "upward left-offset must command bounded negative steer");
  }

  // Downward: robot faces -X, so y < 0.223 is robot's LEFT -> steer right (w_l > w_r, steer < 0)
  {
    StairGait gait(parameters);
    require(gait.start(StairDirection::Down, zero), "start down");
    gait.update(0.05, 0.0, zero);
    const auto poses_neg_y = make_poses_along_stairs(2.70, 0.18, StairDirection::Down, 0.0);
    const auto cmd_r = gait.update(0.1, 0.0, zero, poses_neg_y);
    require(cmd_r.left_wheel_speed_rad_s > cmd_r.right_wheel_speed_rad_s,
            "downward y<0.223 must steer toward +Y (w_l > w_r)");
    require(cmd_r.steer_angle_rad < 0.0 &&
            std::abs(cmd_r.steer_angle_rad) <= parameters.max_stair_steer_rad + 1e-9,
            "downward y<0.223 must command bounded negative steer");

    const auto poses_pos_y = make_poses_along_stairs(2.70, 0.26, StairDirection::Down, 0.0);
    const auto cmd_l = gait.update(0.1, 0.0, zero, poses_pos_y);
    require(cmd_l.left_wheel_speed_rad_s < cmd_l.right_wheel_speed_rad_s,
            "downward y>0.223 must steer toward -Y (w_l < w_r)");
    require(cmd_l.steer_angle_rad > 0.0 &&
            cmd_l.steer_angle_rad <= parameters.max_stair_steer_rad + 1e-9,
            "downward y>0.223 must command bounded positive steer");

    // Cliff-edge anti-reversal check (t=50.23s scenario):
    // y0=-0.12, y4=+0.12 (y_avg=0.0 < 0.223, yaw already angled ~11 deg toward +Y center)
    auto poses_cliff = make_poses_along_stairs(2.70, 0.0, StairDirection::Down, 0.0);
    for (std::size_t i = 0; i < kModuleCount; ++i) {
      poses_cliff[i].y_m = -0.12 + 0.06 * static_cast<double>(i);
    }
    const auto cmd_cliff = gait.update(0.1, 0.0, zero, poses_cliff);
    require(cmd_cliff.left_wheel_speed_rad_s > cmd_cliff.right_wheel_speed_rad_s,
            "cliff-edge recovering robot must keep steering toward center (w_l > w_r)");
    require(cmd_cliff.steer_angle_rad < 0.0,
            "cliff-edge recovering robot must keep negative steer toward center");
  }
}

void test_anti_stall_triggers_and_recovers()
{
  StairGaitParameters parameters;
  parameters.prepare_duration_s = 0.0;
  parameters.prepare_timeout_s = 0.2;
  parameters.max_lift_rate_rad_s = 10.0;
  parameters.stall_detect_time_s = 0.40;
  parameters.stall_recovery_duration_s = 0.50;
  StairGait gait(parameters);

  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Up, zero), "start up");
  gait.update(0.05, 0.0, zero);

  // Move quickly through Stage 1..3 into Stage 4
  StairCommand cmd;
  double adv = 0.0;
  for (int i = 0; i < 80 && gait.closed_loop_stage() < 4U; ++i) {
    const auto poses = make_poses_along_stairs(-2.90, 0.223, StairDirection::Up, adv);
    cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad, poses);
    adv += 0.025;
  }
  require(gait.closed_loop_stage() == 4U, "failed to reach Stage 4 for anti-stall test");

  const auto stuck_poses = make_poses_along_stairs(-2.90, 0.223, StairDirection::Up, adv);
  const auto baseline_cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad, stuck_poses);
  StairCommand stalled_cmd = baseline_cmd;
  bool saw_reverse_backup = false;
  for (int i = 0; i < 15; ++i) {
    stalled_cmd = gait.update(0.05, 0.0, stalled_cmd.lift_positions_rad, stuck_poses);
    if (stalled_cmd.wheel_speed_rad_s < 0.0) {
      saw_reverse_backup = true;
    }
  }

  double max_diff = 0.0;
  for (std::size_t j = 0; j < kLiftJointCount; ++j) {
    max_diff = std::max(max_diff,
        std::abs(stalled_cmd.lift_positions_rad[j] - baseline_cmd.lift_positions_rad[j]));
  }
  require(max_diff > 0.10, "anti-stall did not apply recovery lift pulse when X stayed stuck");
  require(saw_reverse_backup, "anti-stall did not reverse wheels to relieve wall friction");

  // Resume progress and verify no fault
  const auto freed_poses = make_poses_along_stairs(-2.90, 0.223, StairDirection::Up, adv + 0.10);
  const auto resumed_cmd = gait.update(0.05, 0.0, stalled_cmd.lift_positions_rad, freed_poses);
  require(!gait.has_fault(), "gait faulted unexpectedly after stall recovery");
  require(resumed_cmd.wheel_speed_rad_s > 0.0, "wheels did not stay active after stall recovery");
}

void test_excessive_roll_faults_and_recovers_on_cancel()
{
  StairGaitParameters parameters;
  parameters.prepare_duration_s = 0.0;
  parameters.prepare_timeout_s = 0.2;
  parameters.max_roll_deg = 35.0;
  parameters.roll_fault_time_s = 0.25;
  StairGait gait(parameters);

  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Up, zero), "start up");
  gait.update(0.05, 0.0, zero);
  require(gait.phase() == StairPhase::Traverse, "did not enter traverse");

  const auto poses = make_poses_along_stairs(-2.68, 0.223, StairDirection::Up, 0.0);
  const std::array<double, 2> bad_roll{40.0, 5.0};
  StairCommand cmd;
  for (int i = 0; i < 6; ++i) {
    cmd = gait.update(0.06, 0.0, zero, poses, bad_roll);
  }
  require(gait.has_fault(), "excessive roll did not trigger fault");
  require(cmd.wheel_speed_rad_s == 0.0, "wheels did not stop on roll fault");

  gait.cancel(zero);
  require(gait.phase() == StairPhase::Idle, "cancel did not clear roll fault");
}

void test_down_straight_glide_flare_and_wiggle()
{
  StairGaitParameters parameters;
  parameters.prepare_duration_s = 0.0;
  parameters.prepare_timeout_s = 0.2;
  parameters.stall_detect_time_s = 0.40;
  parameters.stall_recovery_duration_s = 0.60;
  StairGait gait(parameters);

  const std::array<double, kLiftJointCount> zero{};
  require(gait.start(StairDirection::Down, zero), "start down");
  gait.update(0.05, 0.0, zero);

  StairCommand cmd;
  double adv = 0.0;
  for (int i = 0; i < 80 && gait.closed_loop_stage() < 3U; ++i) {
    const auto poses = make_poses_along_stairs(2.85, 0.223, StairDirection::Down, adv);
    cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad, poses);
    adv += 0.05;
  }
  require(gait.closed_loop_stage() >= 3U, "failed to reach DOWN Stage 3");

  const std::array<ModulePose, kModuleCount> mid_stair_poses{{
    {0.70, 0.223, 1.29},
    {0.43, 0.223, 1.13},
    {0.16, 0.223, 0.97},
    {-0.11, 0.223, 0.81},
    {-0.38, 0.223, 0.65},
  }};

  for (int i = 0; i < 20; ++i) {
    cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad, mid_stair_poses);
    if (i < 5) {
      // Allow slew rate to settle from Stage 2
      continue;
    }
  }
  // Reset stall timer by advancing slightly, then check straight-glide before stall
  const std::array<ModulePose, kModuleCount> mid_stair_poses2{{
    {0.68, 0.223, 1.28},
    {0.41, 0.223, 1.12},
    {0.14, 0.223, 0.96},
    {-0.13, 0.223, 0.80},
    {-0.40, 0.223, 0.64},
  }};
  cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad, mid_stair_poses2);
  require(maximum_absolute(cmd.lift_positions_rad) < 0.05,
      "mid-stair straight-glide lifts were not near zero");

  double max_abs_during_wiggle = 0.0;
  for (int i = 0; i < 20; ++i) {
    cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad, mid_stair_poses2);
    max_abs_during_wiggle = std::max(
        max_abs_during_wiggle, maximum_absolute(cmd.lift_positions_rad));
  }
  require(max_abs_during_wiggle > 0.05 && max_abs_during_wiggle <= 0.25,
      "down anti-stall wiggle amplitude out of expected (0.05, 0.25] range");
  require(!gait.has_fault(), "down anti-stall faulted unexpectedly");
  require(cmd.wheel_speed_rad_s > 0.0,
      "down wheels stopped unexpectedly during anti-stall");

  const std::array<ModulePose, kModuleCount> bottom_flare_poses{{
    {-0.08, 0.223, 0.83},
    {-0.36, 0.223, 0.67},
    {-0.64, 0.223, 0.51},
    {-0.92, 0.223, 0.35},
    {-1.20, 0.223, 0.18},
  }};
  for (int i = 0; i < 20; ++i) {
    cmd = gait.update(0.05, 0.0, cmd.lift_positions_rad, bottom_flare_poses);
  }
  require(cmd.lift_positions_rad[3] < -0.35,
      "bottom flare did not pitch head parallel to ground");
}

} // namespace

int main()
{
  test_geometry_matches_5_modules_and_9_steps();
  test_profiles_are_bounded_and_directional();
  test_prepare_traverse_level_complete();
  test_joint_error_pauses_drive();
  test_stall_times_out_and_cancel_recovers();
  test_slew_rate_is_limited();
  test_closed_loop_up_completes_v2_multijoint();
  test_closed_loop_down_handles_17mm_and_completes();
  test_lane_tracking_differential_signs();
  test_anti_stall_triggers_and_recovers();
  test_excessive_roll_faults_and_recovers_on_cancel();
  test_down_straight_glide_flare_and_wiggle();
  std::cout << "stair gait tests: PASS\n";
  return 0;
}
