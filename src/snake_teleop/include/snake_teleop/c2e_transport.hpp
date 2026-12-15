#ifndef SNAKE_TELEOP_C2E_TRANSPORT_HPP_
#define SNAKE_TELEOP_C2E_TRANSPORT_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

#include <netinet/in.h>

namespace snake_teleop
{

constexpr std::size_t kC2eModuleCount = 5;
constexpr std::size_t kC2ePacketSize = 1 + kC2eModuleCount * 6;
using C2ePacket = std::array<std::uint8_t, kC2ePacketSize>;

// Wire values only. Joint mapping and physical units belong in a later layer.
struct C2eModuleCommand
{
  int enable = 0;
  int pwm_degrees = 0;
  int sts_value = 0;
  int dc_direction = 0;
  int dc_duty_percent = 0;
};

bool encode_c2e_command(
  const std::array<C2eModuleCommand, kC2eModuleCount> & modules,
  C2ePacket & packet, std::string & error);

enum class C2eEchoStatus
{
  Matched,
  Timeout,
  Mismatch,
  SendError,
  ReceiveError,
};

struct C2eEchoResult
{
  C2eEchoStatus status;
  std::string detail;
};

class C2eUdpClient
{
public:
  C2eUdpClient(const std::string & ipv4_address, std::uint16_t port);
  ~C2eUdpClient();

  C2eUdpClient(const C2eUdpClient &) = delete;
  C2eUdpClient & operator=(const C2eUdpClient &) = delete;

  C2eEchoResult send_and_check(
    const C2ePacket & packet, std::chrono::milliseconds echo_timeout);

private:
  bool discard_pending_datagrams(std::string & error);

  int socket_fd_ = -1;
  sockaddr_in destination_{};
};

}  // namespace snake_teleop

#endif  // SNAKE_TELEOP_C2E_TRANSPORT_HPP_
