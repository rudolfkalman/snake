#include "snake_teleop/c2e_transport.hpp"

#include <array>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

namespace
{

using snake_teleop::C2eEchoStatus;
using snake_teleop::C2eModuleCommand;
using snake_teleop::C2ePacket;
using snake_teleop::C2eUdpClient;
using snake_teleop::kC2eModuleCount;

void require(bool condition, const std::string & message)
{
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

C2ePacket zero_packet()
{
  std::array<C2eModuleCommand, kC2eModuleCount> modules{};
  C2ePacket packet{};
  std::string error;
  require(snake_teleop::encode_c2e_command(modules, packet, error), error);
  return packet;
}

void test_packet_layout_and_ranges()
{
  std::array<C2eModuleCommand, kC2eModuleCount> modules{};
  modules[0] = {1, 90, 0x1234, 1, 35};
  modules[4] = {0, 180, 65535, 0, 100};

  C2ePacket packet{};
  std::string error;
  require(snake_teleop::encode_c2e_command(modules, packet, error), error);
  const C2ePacket expected{
    0x00,
    0x01, 0x5a, 0x34, 0x12, 0x01, 0x23,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0xb4, 0xff, 0xff, 0x00, 0x64};
  require(packet == expected, "31-byte layout or little-endian STS value differed");

  const C2ePacket previous = packet;
  modules[2].pwm_degrees = 181;
  require(!snake_teleop::encode_c2e_command(modules, packet, error),
          "out-of-range PWM angle was accepted");
  require(packet == previous, "failed encoding changed the output packet");
  modules[2].pwm_degrees = 0;
  modules[2].sts_value = -1;
  require(!snake_teleop::encode_c2e_command(modules, packet, error),
          "negative STS value was accepted");
  modules[2].sts_value = 0;
  modules[2].dc_duty_percent = 101;
  require(!snake_teleop::encode_c2e_command(modules, packet, error),
          "out-of-range duty was accepted");
  modules[2].dc_duty_percent = 0;
  modules[2].enable = 2;
  require(!snake_teleop::encode_c2e_command(modules, packet, error),
          "invalid enable flag was accepted");
  modules[2].enable = 0;
  modules[2].dc_direction = -1;
  require(!snake_teleop::encode_c2e_command(modules, packet, error),
          "invalid DC direction was accepted");
}

enum class ReplyKind { Exact, Changed, ChangedThenExact, Short, WrongSource, None };

C2eEchoStatus check_reply(ReplyKind reply_kind)
{
  const int server_fd = socket(AF_INET, SOCK_DGRAM, 0);
  require(server_fd >= 0, "could not create mock UDP socket");

  sockaddr_in server_address{};
  server_address.sin_family = AF_INET;
  server_address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  require(bind(server_fd, reinterpret_cast<sockaddr *>(&server_address),
               sizeof(server_address)) == 0, "could not bind mock UDP socket");
  socklen_t address_size = sizeof(server_address);
  require(getsockname(server_fd, reinterpret_cast<sockaddr *>(&server_address),
                      &address_size) == 0, "could not read mock UDP port");

  C2eUdpClient client("127.0.0.1", ntohs(server_address.sin_port));
  const C2ePacket packet = zero_packet();
  std::thread server([&]() {
      C2ePacket received{};
      sockaddr_in client_address{};
      socklen_t client_size = sizeof(client_address);
      const ssize_t length = recvfrom(
        server_fd, received.data(), received.size(), 0,
        reinterpret_cast<sockaddr *>(&client_address), &client_size);
      require(length == static_cast<ssize_t>(packet.size()),
              "mock receiver did not get a complete packet");
      require(received == packet, "mock receiver got altered bytes");

      if (reply_kind == ReplyKind::None) {
        return;
      }
      if (reply_kind == ReplyKind::Changed ||
      reply_kind == ReplyKind::ChangedThenExact)
      {
        received[1] = 1;
      }
      const int reply_fd = reply_kind == ReplyKind::WrongSource ?
      socket(AF_INET, SOCK_DGRAM, 0) : server_fd;
      require(reply_fd >= 0, "could not create reply socket");
      const std::size_t reply_size = reply_kind == ReplyKind::Short ?
      received.size() - 1 : received.size();
      require(sendto(reply_fd, received.data(), reply_size, 0,
                     reinterpret_cast<sockaddr *>(&client_address), client_size) ==
              static_cast<ssize_t>(reply_size), "mock echo send failed");
      if (reply_kind == ReplyKind::ChangedThenExact) {
        received[1] = 0;
        require(sendto(server_fd, received.data(), received.size(), 0,
                       reinterpret_cast<sockaddr *>(&client_address), client_size) ==
                static_cast<ssize_t>(received.size()), "corrected echo send failed");
      }
      if (reply_fd != server_fd) {
        close(reply_fd);
      }
    });

  const auto result = client.send_and_check(packet, std::chrono::milliseconds(800));
  server.join();
  close(server_fd);
  return result.status;
}

void test_udp_echo()
{
  require(check_reply(ReplyKind::Exact) == C2eEchoStatus::Matched,
          "exact echo was not accepted");
  require(check_reply(ReplyKind::Changed) == C2eEchoStatus::Mismatch,
          "changed echo was accepted");
  require(check_reply(ReplyKind::ChangedThenExact) == C2eEchoStatus::Matched,
          "correct echo after a mismatch was not accepted");
  require(check_reply(ReplyKind::Short) == C2eEchoStatus::Mismatch,
          "short echo was accepted");
  require(check_reply(ReplyKind::WrongSource) == C2eEchoStatus::Timeout,
          "echo from another UDP port was accepted");
  require(check_reply(ReplyKind::None) == C2eEchoStatus::Timeout,
          "missing echo was accepted");
}

}  // namespace

int main()
{
  test_packet_layout_and_ranges();
  test_udp_echo();
  std::cout << "C2E encoding and UDP echo tests passed\n";
}
