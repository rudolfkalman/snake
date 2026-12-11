#include <functional>
#include <memory>
#include <string>
#include <map>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

// /joint_states_ideal（joint_state_publisher_gui の出力）の関節角を、
// Gazebo の位置指令 /model/snake/joint/<joint>/cmd_pos へ転送する。
class SnakeBridge : public rclcpp::Node {
public:
  SnakeBridge() : Node("snake_bridge") {
    // 転送する関節名の接頭辞。既定は lift だけで、snake_controller が出す
    // steer の指令と競合しない。snake_controller を起動しない JSP 版
    // （snake_bringup_jsp.launch.py）では lift と steer を指定する。
    joint_prefixes_ = this->declare_parameter<std::vector<std::string>>(
      "joint_prefixes", std::vector<std::string>{"lift"});

    std::string prefix_list;
    for (const auto &prefix : joint_prefixes_) {
      if (!prefix_list.empty()) {
        prefix_list += ", ";
      }
      prefix_list += prefix;
    }
    if (joint_prefixes_.empty()) {
      RCLCPP_WARN(this->get_logger(), "joint_prefixes is empty; no joint will be forwarded");
    } else {
      RCLCPP_INFO(this->get_logger(), "Forwarding joints that start with: %s", prefix_list.c_str());
    }

    sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states_ideal", 10, std::bind(&SnakeBridge::callback, this, std::placeholders::_1));
  }
private:
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr> pubs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  std::vector<std::string> joint_prefixes_;

  bool is_forwarded(const std::string &name) const {
    for (const auto &prefix : joint_prefixes_) {
      if (name.rfind(prefix, 0) == 0) {
        return true;
      }
    }
    return false;
  }

  void callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    for (size_t i = 0; i < msg->name.size(); ++i) {
      if (i >= msg->position.size()) {
        continue;
      }
      const std::string &n = msg->name[i];
      if (is_forwarded(n)) {
        if (pubs_.find(n) == pubs_.end()) {
          pubs_[n] = this->create_publisher<std_msgs::msg::Float64>("/model/snake/joint/" + n + "/cmd_pos", 10);
        }
        auto out = std_msgs::msg::Float64();
        out.data = msg->position[i];
        pubs_[n]->publish(out);
      }
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SnakeBridge>());
  rclcpp::shutdown();
  return 0;
}
