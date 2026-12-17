#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

using namespace std::chrono_literals;

class C2ESenderNode : public rclcpp::Node {
 public:
  C2ESenderNode() : Node("c2e_sender_node") {
    // パラメータ宣言（実機仕様に合わせてlaunchやyamlで調整可能）
    this->declare_parameter<std::string>("c2e_ip", "192.168.1.107");
    this->declare_parameter<int>("c2e_port", 5000);
    this->declare_parameter<int>("snapshot_port", 5001);
    this->declare_parameter<double>("joy_timeout", 0.25);
    this->declare_parameter<int>("pwm_neutral", 90);
    this->declare_parameter<int>("pwm_range", 45);
    this->declare_parameter<int>("sts_neutral", 2048);
    this->declare_parameter<int>("sts_range", 1024);
    this->declare_parameter<int>("max_dc_duty", 100);

    c2e_ip_ = this->get_parameter("c2e_ip").as_string();
    c2e_port_ = this->get_parameter("c2e_port").as_int();
    snapshot_port_ = this->get_parameter("snapshot_port").as_int();
    joy_timeout_ = this->get_parameter("joy_timeout").as_double();

    // UDPソケット初期化（送信＋Echo受信用）
    tx_sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (tx_sock_ < 0) {
      RCLCPP_FATAL(this->get_logger(), "Failed to create TX UDP socket");
      throw std::runtime_error("socket error");
    }
    fcntl(tx_sock_, F_SETFL, O_NONBLOCK);

    std::memset(&dest_addr_, 0, sizeof(dest_addr_));
    dest_addr_.sin_family = AF_INET;
    dest_addr_.sin_port = htons(static_cast<uint16_t>(c2e_port_));
    inet_pton(AF_INET, c2e_ip_.c_str(), &dest_addr_.sin_addr);

    // UDPソケット初期化（C2EからのCAN snapshot: port 5001受信用）
    rx_snap_sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (rx_snap_sock_ >= 0) {
      fcntl(rx_snap_sock_, F_SETFL, O_NONBLOCK);
      sockaddr_in local_addr{};
      local_addr.sin_family = AF_INET;
      local_addr.sin_addr.s_addr = INADDR_ANY;
      local_addr.sin_port = htons(static_cast<uint16_t>(snapshot_port_));
      if (bind(rx_snap_sock_, reinterpret_cast<sockaddr *>(&local_addr),
               sizeof(local_addr)) < 0) {
        RCLCPP_WARN(this->get_logger(),
                    "Failed to bind snapshot port %d", snapshot_port_);
      }
    }

    // Subscribers
    sub_joy_ = this->create_subscription<sensor_msgs::msg::Joy>(
        "/joy", 10,
        std::bind(&C2ESenderNode::onJoy, this, std::placeholders::_1));

    sub_estop_ = this->create_subscription<std_msgs::msg::Bool>(
        "/robot/emergency_stop", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          emergency_stop_ = msg->data;
          if (emergency_stop_) {
            RCLCPP_WARN(this->get_logger(),
                        "EMERGENCY STOP activated from GUI!");
          }
        });

    sub_mode_ = this->create_subscription<std_msgs::msg::String>(
        "/robot/drive_mode", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          drive_mode_ = msg->data;
          RCLCPP_INFO(this->get_logger(), "Drive mode changed: %s",
                      drive_mode_.c_str());
        });

    sub_light_ = this->create_subscription<std_msgs::msg::Bool>(
        "/robot/light_cmd", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          light_on_ = msg->data;
        });

    // Publishers (GUI表示用)
    pub_link_status_ =
        this->create_publisher<std_msgs::msg::Bool>("/c2e/link_status", 10);
    pub_can_snapshot_ = this->create_publisher<std_msgs::msg::UInt8MultiArray>(
        "/c2e/can_snapshot", 10);

    last_joy_time_ = this->now();
    last_echo_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    // 33ms周期タイマー（約30Hz）
    timer_ = this->create_wall_timer(
        33ms, std::bind(&C2ESenderNode::onTimer, this));

    RCLCPP_INFO(this->get_logger(),
                "C2E Sender Node started -> %s:%d (snapshot port: %d)",
                c2e_ip_.c_str(), c2e_port_, snapshot_port_);
  }

  ~C2ESenderNode() override {
    // 終了時に安全パケットを1回送信
    auto safe_pkt = buildSafePacket();
    sendto(tx_sock_, safe_pkt.data(), safe_pkt.size(), 0,
           reinterpret_cast<sockaddr *>(&dest_addr_), sizeof(dest_addr_));
    if (tx_sock_ >= 0) close(tx_sock_);
    if (rx_snap_sock_ >= 0) close(rx_snap_sock_);
  }

 private:
  void onJoy(const sensor_msgs::msg::Joy::SharedPtr msg) {
    last_joy_ = *msg;
    last_joy_time_ = this->now();
    has_joy_ = true;
  }

  // 安全パケット生成（Enable=0, DC duty=0, 中立角）
  std::array<uint8_t, 31> buildSafePacket() {
    std::array<uint8_t, 31> pkt{};
    pkt[0] = 0x00;  // Packet type 0x00
    uint16_t sts_neu =
        static_cast<uint16_t>(this->get_parameter("sts_neutral").as_int());
    uint8_t pwm_neu =
        static_cast<uint8_t>(this->get_parameter("pwm_neutral").as_int());

    for (int m = 0; m < 5; ++m) {
      int offset = 1 + m * 6;
      pkt[offset + 0] = 0;  // Enable = 0
      pkt[offset + 1] = pwm_neu;
      pkt[offset + 2] = static_cast<uint8_t>(sts_neu & 0xFF);         // LSB
      pkt[offset + 3] = static_cast<uint8_t>((sts_neu >> 8) & 0xFF);  // MSB
      pkt[offset + 4] = 0;  // DC dir = 0
      pkt[offset + 5] = 0;  // DC duty = 0%
    }
    return pkt;
  }

  // 通常制御パケット生成
  std::array<uint8_t, 31> buildControlPacket() {
    auto pkt = buildSafePacket();

    // 配列長チェック（最低4軸あることを前提、不足時は安全パケットを返す）
    if (last_joy_.axes.size() < 4) {
      return pkt;
    }

    int pwm_neu = this->get_parameter("pwm_neutral").as_int();
    int pwm_rng = this->get_parameter("pwm_range").as_int();
    int sts_neu = this->get_parameter("sts_neutral").as_int();
    int sts_rng = this->get_parameter("sts_range").as_int();
    int max_duty = this->get_parameter("max_dc_duty").as_int();

    // 階段昇降モード時は速度上限を制限する等の差別化が可能
    double speed_scale = (drive_mode_ == "stairs") ? 0.6 : 1.0;

    // ※以下は仮マッピング（実機のcontroller_mapping.txtに合わせて軸番号を調整）
    double steer_input = std::clamp(static_cast<double>(last_joy_.axes[0]), -1.0, 1.0);
    double lift_input = std::clamp(static_cast<double>(last_joy_.axes[1]), -1.0, 1.0);
    double drive_input = std::clamp(static_cast<double>(last_joy_.axes[3]), -1.0, 1.0) * speed_scale;

    uint8_t pwm_val = static_cast<uint8_t>(
        std::clamp(static_cast<int>(std::round(pwm_neu + steer_input * pwm_rng)), 0, 180));
    uint16_t sts_val = static_cast<uint16_t>(
        std::clamp(static_cast<int>(std::round(sts_neu + lift_input * sts_rng)), 0, 4095));

    uint8_t dc_dir = (drive_input >= 0.0) ? 1 : 0;
    uint8_t dc_duty = static_cast<uint8_t>(
        std::clamp(static_cast<int>(std::round(std::abs(drive_input) * 100.0)), 0, max_duty));

    // Module 1〜5 へのパッキング (Little-Endian)
    for (int m = 0; m < 5; ++m) {
      int offset = 1 + m * 6;
      pkt[offset + 0] = 1;  // Enable = 1
      pkt[offset + 1] = pwm_val;
      pkt[offset + 2] = static_cast<uint8_t>(sts_val & 0xFF);
      pkt[offset + 3] = static_cast<uint8_t>((sts_val >> 8) & 0xFF);
      pkt[offset + 4] = dc_dir;
      pkt[offset + 5] = dc_duty;
    }

    return pkt;
  }

  void onTimer() {
    auto now = this->now();
    bool is_timeout = !has_joy_ || ((now - last_joy_time_).seconds() > joy_timeout_);

    std::array<uint8_t, 31> tx_pkt;
    if (emergency_stop_ || is_timeout) {
      tx_pkt = buildSafePacket();
    } else {
      tx_pkt = buildControlPacket();
    }

    // 1. UDP送信 (31 byte -> port 5000)
    ssize_t sent = sendto(tx_sock_, tx_pkt.data(), tx_pkt.size(), 0,
                          reinterpret_cast<sockaddr *>(&dest_addr_),
                          sizeof(dest_addr_));
    if (sent != 31) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "UDP send incomplete: %zd bytes", sent);
    }

    // 2. C2E Echo受信確認
    uint8_t echo_buf[64];
    sockaddr_in src_addr{};
    socklen_t addr_len = sizeof(src_addr);
    ssize_t echo_len = recvfrom(tx_sock_, echo_buf, sizeof(echo_buf), 0,
                                reinterpret_cast<sockaddr *>(&src_addr), &addr_len);
    if (echo_len == 31 && std::memcmp(echo_buf, tx_pkt.data(), 31) == 0) {
      last_echo_time_ = now;
    }

    // 3. CAN Snapshot受信確認 (type 0x02, 46 byte -> port 5001)
    if (rx_snap_sock_ >= 0) {
      uint8_t snap_buf[64];
      ssize_t snap_len = recvfrom(rx_snap_sock_, snap_buf, sizeof(snap_buf), 0,
                                  nullptr, nullptr);
      if (snap_len == 46 && snap_buf[0] == 0x02) {
        last_echo_time_ = now;  // Snapshot受信も生存確認とみなす
        std_msgs::msg::UInt8MultiArray snap_msg;
        snap_msg.data.assign(snap_buf, snap_buf + 46);
        pub_can_snapshot_->publish(snap_msg);
      }
    }

    // 4. リンク生存判定をGUIへ通知（0.5秒以内にEchoまたはSnapshotがあればONLINE）
    std_msgs::msg::Bool link_msg;
    link_msg.data = ((now - last_echo_time_).seconds() < 0.5);
    pub_link_status_->publish(link_msg);
  }

  std::string c2e_ip_;
  int c2e_port_;
  int snapshot_port_;
  double joy_timeout_;

  int tx_sock_{-1};
  int rx_snap_sock_{-1};
  sockaddr_in dest_addr_{};

  bool has_joy_{false};
  bool emergency_stop_{false};
  bool light_on_{false};
  std::string drive_mode_{"normal"};
  sensor_msgs::msg::Joy last_joy_;
  rclcpp::Time last_joy_time_;
  rclcpp::Time last_echo_time_;

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_estop_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_mode_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_light_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_link_status_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr pub_can_snapshot_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<C2ESenderNode>());
  rclcpp::shutdown();
  return 0;
}