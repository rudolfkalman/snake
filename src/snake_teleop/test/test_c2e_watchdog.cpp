#include "snake_teleop/c2e_watchdog.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{

using snake_teleop::C2eBlockReason;
using snake_teleop::C2eEchoStatus;
using snake_teleop::C2eWatchdog;
using namespace std::chrono_literals;

void require(bool condition, const std::string & message)
{
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

void test_startup_and_recovery()
{
  const C2eWatchdog::Clock::time_point start{};
  C2eWatchdog watchdog(250ms, 250ms);
  require(watchdog.block_reason(start) == C2eBlockReason::NoCommand,
          "startup allowed an active command");

  watchdog.note_command(false, start);
  require(watchdog.block_reason(start) == C2eBlockReason::JoyStale,
          "missing Joy freshness was accepted");
  watchdog.note_command(true, start);
  require(watchdog.block_reason(start) == C2eBlockReason::EchoUnconfirmed,
          "startup allowed a command before a matching echo");

  watchdog.note_echo(C2eEchoStatus::Matched, start);
  require(watchdog.block_reason(start + 250ms) == C2eBlockReason::Ready,
          "fresh command and echo were rejected at the deadline");
  watchdog.note_command(false, start + 251ms);
  require(watchdog.block_reason(start + 251ms) == C2eBlockReason::JoyStale,
          "a stale Joy flag did not block immediately");
  watchdog.note_command(true, start + 252ms);
  watchdog.note_echo(C2eEchoStatus::Matched, start + 252ms);
  require(watchdog.block_reason(start + 252ms) == C2eBlockReason::Ready,
          "fresh input and echo did not restore readiness");
}

void test_command_and_echo_timeouts()
{
  const C2eWatchdog::Clock::time_point start{};
  C2eWatchdog watchdog(250ms, 100ms);
  watchdog.note_command(true, start);
  watchdog.note_echo(C2eEchoStatus::Matched, start);
  watchdog.note_command(true, start + 101ms);
  require(watchdog.block_reason(start + 101ms) == C2eBlockReason::EchoStale,
          "old echo remained valid");

  watchdog.note_echo(C2eEchoStatus::Matched, start + 102ms);
  require(watchdog.block_reason(start + 102ms) == C2eBlockReason::Ready,
          "new echo did not restore readiness");
  watchdog.note_echo(C2eEchoStatus::Matched, start + 351ms);
  require(watchdog.block_reason(start + 351ms) == C2eBlockReason::Ready,
          "command was rejected at its deadline");
  require(watchdog.block_reason(start + 352ms) == C2eBlockReason::CommandStale,
          "old command remained valid");
}

void test_echo_failures_disarm()
{
  const C2eWatchdog::Clock::time_point start{};
  C2eWatchdog watchdog(250ms, 250ms);
  watchdog.note_command(true, start);

  const C2eEchoStatus failures[] = {
    C2eEchoStatus::Timeout,
    C2eEchoStatus::Mismatch,
    C2eEchoStatus::SendError,
    C2eEchoStatus::ReceiveError,
  };
  for (const auto failure : failures) {
    watchdog.note_echo(C2eEchoStatus::Matched, start);
    watchdog.note_echo(failure, start);
    require(watchdog.block_reason(start) == C2eBlockReason::EchoUnconfirmed,
            "failed echo did not block an active command");
  }
}

void test_invalid_timeout_configuration()
{
  bool rejected = false;
  try {
    C2eWatchdog watchdog(0ms, 250ms);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  require(rejected, "zero command timeout was accepted");
}

}  // namespace

int main()
{
  test_startup_and_recovery();
  test_command_and_echo_timeouts();
  test_echo_failures_disarm();
  test_invalid_timeout_configuration();
  std::cout << "C2E watchdog tests passed\n";
}
