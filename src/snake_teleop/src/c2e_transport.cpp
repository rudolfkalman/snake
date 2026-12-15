#include "snake_teleop/c2e_transport.hpp"

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace snake_teleop
{
namespace
{

bool in_range(int value, int minimum, int maximum)
{
  return value >= minimum && value <= maximum;
}

bool valid_module(const C2eModuleCommand & module)
{
  return in_range(module.enable, 0, 1) &&
         in_range(module.pwm_degrees, 0, 180) &&
         in_range(module.sts_value, 0, 65535) &&
         in_range(module.dc_direction, 0, 1) &&
         in_range(module.dc_duty_percent, 0, 100);
}

bool same_endpoint(const sockaddr_in & actual, const sockaddr_in & expected)
{
  return actual.sin_family == AF_INET &&
         actual.sin_addr.s_addr == expected.sin_addr.s_addr &&
         actual.sin_port == expected.sin_port;
}

}  // namespace

bool encode_c2e_command(
  const std::array<C2eModuleCommand, kC2eModuleCount> & modules,
  C2ePacket & packet, std::string & error)
{
  C2ePacket encoded{};
  for (std::size_t i = 0; i < modules.size(); ++i) {
    const auto & module = modules[i];
    if (!valid_module(module)) {
      error = "module " + std::to_string(i + 1) + " has an out-of-range field";
      return false;
    }

    const std::size_t offset = 1 + i * 6;
    encoded[offset] = static_cast<std::uint8_t>(module.enable);
    encoded[offset + 1] = static_cast<std::uint8_t>(module.pwm_degrees);
    encoded[offset + 2] = static_cast<std::uint8_t>(module.sts_value & 0xff);
    encoded[offset + 3] = static_cast<std::uint8_t>(module.sts_value >> 8);
    encoded[offset + 4] = static_cast<std::uint8_t>(module.dc_direction);
    encoded[offset + 5] = static_cast<std::uint8_t>(module.dc_duty_percent);
  }

  packet = encoded;
  error.clear();
  return true;
}

C2eUdpClient::C2eUdpClient(
  const std::string & ipv4_address, std::uint16_t port)
{
  if (port == 0) {
    throw std::invalid_argument("UDP destination port must be nonzero");
  }
  destination_.sin_family = AF_INET;
  destination_.sin_port = htons(port);
  if (inet_pton(AF_INET, ipv4_address.c_str(), &destination_.sin_addr) != 1) {
    throw std::invalid_argument("UDP destination must be an IPv4 address");
  }

  socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
  if (socket_fd_ < 0) {
    throw std::system_error(errno, std::generic_category(), "UDP socket");
  }
}

C2eUdpClient::~C2eUdpClient()
{
  if (socket_fd_ >= 0) {
    close(socket_fd_);
  }
}

bool C2eUdpClient::discard_pending_datagrams(std::string & error)
{
  std::array<std::uint8_t, 2048> buffer{};
  while (true) {
    const ssize_t received = recvfrom(
      socket_fd_, buffer.data(), buffer.size(), MSG_DONTWAIT, nullptr, nullptr);
    if (received >= 0) {
      continue;
    }
    if (errno == EINTR) {
      continue;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return true;
    }
    error = std::strerror(errno);
    return false;
  }
}

C2eEchoResult C2eUdpClient::send_and_check(
  const C2ePacket & packet, std::chrono::milliseconds echo_timeout)
{
  if (echo_timeout.count() <= 0) {
    return {C2eEchoStatus::ReceiveError, "echo timeout must be positive"};
  }

  std::string drain_error;
  if (!discard_pending_datagrams(drain_error)) {
    return {C2eEchoStatus::ReceiveError, drain_error};
  }

  const ssize_t sent = sendto(
    socket_fd_, packet.data(), packet.size(), 0,
    reinterpret_cast<const sockaddr *>(&destination_), sizeof(destination_));
  if (sent != static_cast<ssize_t>(packet.size())) {
    return {C2eEchoStatus::SendError,
      sent < 0 ? std::strerror(errno) : "short UDP send"};
  }

  const auto deadline = std::chrono::steady_clock::now() + echo_timeout;
  bool saw_mismatch = false;
  std::array<std::uint8_t, 2048> echo{};
  while (true) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      break;
    }
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - now);
    pollfd poll_descriptor{socket_fd_, POLLIN, 0};
    const int ready = poll(&poll_descriptor, 1, static_cast<int>(remaining.count()));
    if (ready < 0 && errno == EINTR) {
      continue;
    }
    if (ready < 0) {
      return {C2eEchoStatus::ReceiveError, std::strerror(errno)};
    }
    if (ready == 0) {
      break;
    }

    sockaddr_in sender{};
    socklen_t sender_size = sizeof(sender);
    const ssize_t received = recvfrom(
      socket_fd_, echo.data(), echo.size(), 0,
      reinterpret_cast<sockaddr *>(&sender), &sender_size);
    if (received < 0 && errno == EINTR) {
      continue;
    }
    if (received < 0) {
      return {C2eEchoStatus::ReceiveError, std::strerror(errno)};
    }
    if (!same_endpoint(sender, destination_)) {
      continue;
    }
    if (received == static_cast<ssize_t>(packet.size()) &&
      std::memcmp(echo.data(), packet.data(), packet.size()) == 0)
    {
      return {C2eEchoStatus::Matched, "echo matched"};
    }
    saw_mismatch = true;
  }

  if (saw_mismatch) {
    return {C2eEchoStatus::Mismatch, "echo length or payload differed"};
  }
  return {C2eEchoStatus::Timeout, "no matching echo before deadline"};
}

}  // namespace snake_teleop
