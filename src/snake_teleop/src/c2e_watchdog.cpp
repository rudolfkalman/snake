#include "snake_teleop/c2e_watchdog.hpp"

#include <stdexcept>

namespace snake_teleop
{
namespace
{

bool is_stale(
  C2eWatchdog::Clock::time_point now,
  C2eWatchdog::Clock::time_point last_seen,
  std::chrono::milliseconds timeout)
{
  return now < last_seen || now - last_seen > timeout;
}

}  // namespace

C2eWatchdog::C2eWatchdog(
  std::chrono::milliseconds command_timeout,
  std::chrono::milliseconds echo_max_age)
: command_timeout_(command_timeout), echo_max_age_(echo_max_age)
{
  if (command_timeout.count() <= 0 || echo_max_age.count() <= 0) {
    throw std::invalid_argument("C2E watchdog timeouts must be positive");
  }
}

void C2eWatchdog::note_command(bool joy_fresh, Clock::time_point received_at)
{
  last_command_ = received_at;
  joy_fresh_ = joy_fresh;
}

void C2eWatchdog::note_echo(C2eEchoStatus status, Clock::time_point received_at)
{
  if (status == C2eEchoStatus::Matched) {
    last_matching_echo_ = received_at;
  } else {
    last_matching_echo_.reset();
  }
}

C2eBlockReason C2eWatchdog::block_reason(Clock::time_point now) const
{
  if (!last_command_) {
    return C2eBlockReason::NoCommand;
  }
  if (!joy_fresh_) {
    return C2eBlockReason::JoyStale;
  }
  if (is_stale(now, *last_command_, command_timeout_)) {
    return C2eBlockReason::CommandStale;
  }
  if (!last_matching_echo_) {
    return C2eBlockReason::EchoUnconfirmed;
  }
  if (is_stale(now, *last_matching_echo_, echo_max_age_)) {
    return C2eBlockReason::EchoStale;
  }
  return C2eBlockReason::Ready;
}

}  // namespace snake_teleop
