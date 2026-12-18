#ifndef SNAKE_TELEOP_C2E_WATCHDOG_HPP_
#define SNAKE_TELEOP_C2E_WATCHDOG_HPP_

#include <chrono>
#include <optional>

#include "snake_teleop/c2e_transport.hpp"

namespace snake_teleop
{

enum class C2eBlockReason
{
  Ready,
  NoCommand,
  JoyStale,
  CommandStale,
  EchoUnconfirmed,
  EchoStale,
};

class C2eWatchdog
{
public:
  using Clock = std::chrono::steady_clock;

  C2eWatchdog(
    std::chrono::milliseconds command_timeout,
    std::chrono::milliseconds echo_max_age);

  void note_command(bool joy_fresh, Clock::time_point received_at);
  void note_echo(C2eEchoStatus status, Clock::time_point received_at);
  C2eBlockReason block_reason(Clock::time_point now) const;

private:
  std::chrono::milliseconds command_timeout_;
  std::chrono::milliseconds echo_max_age_;
  std::optional<Clock::time_point> last_command_;
  std::optional<Clock::time_point> last_matching_echo_;
  bool joy_fresh_ = false;
};

}  // namespace snake_teleop

#endif  // SNAKE_TELEOP_C2E_WATCHDOG_HPP_
