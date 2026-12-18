#include <QApplication>
#include <QCloseEvent>
#include <QCheckBox>
#include <QGridLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QSlider>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <memory>
#include <array>
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>

class SnakeControlWindow final : public QMainWindow
{
public:
  explicit SnakeControlWindow(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    setWindowTitle("Snake hardware control");
    auto * root = new QWidget(this);
    auto * layout = new QVBoxLayout(root);
    auto * info = new QLabel(
      "前後左右はゲームコントローラで操作します。\n"
      "通常はIK操舵、手動モードでは下の角度指定を使います。\n"
      "DualSense: Create=モータOFF、L3=初期姿勢、Options=Livox停止、R3=Livox再開\n"
      "×=開く、○=閉じる、□=上げる、△=下げる", root);
    layout->addWidget(info);

    enable_button_ = new QPushButton("モータ電源: OFF", root);
    enable_button_->setCheckable(true);
    layout->addWidget(enable_button_);
    connect(enable_button_, &QPushButton::toggled, this, [this](bool enabled) {
      std_msgs::msg::Bool msg;
      msg.data = enabled;
      enable_pub_->publish(msg);
      enable_button_->setText(enabled ? "モータ電源: ON" : "モータ電源: OFF");
    });

    auto * lift_label = new QLabel(
      "Lift 1〜4（中央0°、上下各90°）", root);
    layout->addWidget(lift_label);
    auto * lifts = new QGridLayout();
    const std::array<QString, 4> lift_names = {"Lift 1", "Lift 2", "Lift 3", "Lift 4"};
    for (size_t i = 0; i < lift_sliders_.size(); ++i) {
      auto * name = new QLabel(lift_names[i], root);
      auto * slider = new QSlider(Qt::Horizontal, root);
      slider->setRange(-90, 90);
      slider->setValue(0);
      slider->setTickPosition(QSlider::TicksBelow);
      slider->setTickInterval(30);
      lift_sliders_[i] = slider;
      lifts->addWidget(name, static_cast<int>(i), 0);
      lifts->addWidget(slider, static_cast<int>(i), 1);
      connect(slider, &QSlider::valueChanged, this, [this](int) {
        publish_lifts();
      });
    }
    layout->addLayout(lifts);

    manual_steer_mode_ = new QCheckBox("ステア角度を手動指定する", root);
    layout->addWidget(manual_steer_mode_);
    auto * steer_label = new QLabel(
      "手動モード時のみ有効（各関節 -90°〜+90°）", root);
    layout->addWidget(steer_label);
    auto * steers = new QGridLayout();
    const std::array<QString, 4> steer_names = {
      "Yaw 1", "Yaw 2", "Yaw 3", "Yaw 4"};
    for (size_t i = 0; i < steer_sliders_.size(); ++i) {
      auto * name = new QLabel(steer_names[i], root);
      auto * slider = new QSlider(Qt::Horizontal, root);
      slider->setRange(-90, 90);
      slider->setValue(0);
      slider->setTickPosition(QSlider::TicksBelow);
      slider->setTickInterval(30);
      slider->setEnabled(false);
      steer_sliders_[i] = slider;
      steers->addWidget(name, static_cast<int>(i), 0);
      steers->addWidget(slider, static_cast<int>(i), 1);
      connect(slider, &QSlider::valueChanged, this, [this](int) {
        if (manual_steer_mode_->isChecked()) publish_manual_steering();
      });
    }
    layout->addLayout(steers);
    connect(manual_steer_mode_, &QCheckBox::toggled, this, [this](bool enabled) {
      std_msgs::msg::Bool msg;
      msg.data = enabled;
      manual_mode_pub_->publish(msg);
      for (auto * slider : steer_sliders_) slider->setEnabled(enabled);
      if (enabled) publish_manual_steering();
    });

    reset_pose_button_ = new QPushButton("初期姿勢へ（Lift・Yawを中央）", root);
    layout->addWidget(reset_pose_button_);
    pose_status_ = new QLabel("初期姿勢へ戻すと、手動操舵モードで中央を保持します。", root);
    layout->addWidget(pose_status_);
    connect(reset_pose_button_, &QPushButton::clicked, this, [this]() {
      for (auto * slider : lift_sliders_) {
        const QSignalBlocker block(slider);
        slider->setValue(0);
      }
      for (auto * slider : steer_sliders_) {
        const QSignalBlocker block(slider);
        slider->setValue(0);
      }
      manual_steer_mode_->setChecked(true);
      std_msgs::msg::Bool mode;
      mode.data = true;
      manual_mode_pub_->publish(mode);
      publish_lifts();
      publish_manual_steering();
      pose_status_->setText("中央への指令を送信。通常のIK操舵に戻すときは手動指定を解除。");
    });

    auto * lidar_buttons = new QGridLayout();
    livox_stop_ = new QPushButton("Livox モータ停止", root);
    livox_start_ = new QPushButton("Livox モータ再開", root);
    lidar_buttons->addWidget(livox_stop_, 0, 0);
    lidar_buttons->addWidget(livox_start_, 0, 1);
    layout->addLayout(lidar_buttons);
    livox_status_ = new QLabel("Livox: 未確認", root);
    layout->addWidget(livox_status_);
    connect(livox_stop_, &QPushButton::clicked, this, [this]() { set_livox_motor(false); });
    connect(livox_start_, &QPushButton::clicked, this, [this]() { set_livox_motor(true); });

    auto * servo_label = new QLabel(
      "0x101 追加サーボ（ボタンを押すと端位置へ移動）", root);
    layout->addWidget(servo_label);
    auto * servos = new QGridLayout();
    auto * open = new QPushButton("開く", root);
    auto * close = new QPushButton("閉じる", root);
    auto * up = new QPushButton("上げる", root);
    auto * down = new QPushButton("下げる", root);
    servos->addWidget(open, 0, 0);
    servos->addWidget(close, 0, 1);
    servos->addWidget(up, 1, 0);
    servos->addWidget(down, 1, 1);
    layout->addLayout(servos);
    connect(open, &QPushButton::clicked, this, [this]() { servo_a_ = 0; publish_servos(); });
    connect(close, &QPushButton::clicked, this, [this]() { servo_a_ = 180; publish_servos(); });
    connect(up, &QPushButton::clicked, this, [this]() { servo_b_ = 90; publish_servos(); });
    connect(down, &QPushButton::clicked, this, [this]() { servo_b_ = 180; publish_servos(); });

    status_ = new QLabel("追加サーボ: 0° / 90°", root);
    layout->addWidget(status_);
    setCentralWidget(root);
    resize(650, 800);

    spin_timer_ = new QTimer(this);
    connect(spin_timer_, &QTimer::timeout, this, [this]() {
      rclcpp::spin_some(node_);
      publish_lifts();
      if (manual_steer_mode_->isChecked()) publish_manual_steering();
    });
    spin_timer_->start(50);

    joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10, [this](sensor_msgs::msg::Joy::SharedPtr msg) {
        handle_controller_buttons(msg->buttons);
      });
  }

protected:
  void closeEvent(QCloseEvent * event) override
  {
    std_msgs::msg::Bool mode_msg;
    mode_msg.data = false;
    manual_mode_pub_->publish(mode_msg);
    if (enable_button_->isChecked()) {
      std_msgs::msg::Bool msg;
      msg.data = false;
      enable_pub_->publish(msg);
    }
    QMainWindow::closeEvent(event);
  }

private:
  void set_livox_motor(bool running)
  {
    if (!livox_client_->service_is_ready()) {
      livox_status_->setText("Livox: ドライバの操作サービスに接続できません");
      return;
    }
    livox_stop_->setEnabled(false);
    livox_start_->setEnabled(false);
    livox_status_->setText(running ? "Livox: 再開を要求中…" : "Livox: 停止を要求中…");
    const auto generation = ++livox_request_generation_;
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = running;
    const auto pending = livox_client_->async_send_request(request,
      [this, running, generation](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
        if (generation != livox_request_generation_) return;
        ++livox_request_generation_;
        const auto response = future.get();
        livox_stop_->setEnabled(true);
        livox_start_->setEnabled(true);
        livox_status_->setText(response->success ?
          (running ? "Livox: 再開指令を機器が受理" : "Livox: 停止指令を機器が受理") :
          "Livox: " + QString::fromStdString(response->message));
      });
    QTimer::singleShot(4000, this, [this, generation, id = pending.request_id]() {
      if (generation != livox_request_generation_) return;
      ++livox_request_generation_;
      livox_client_->remove_pending_request(id);
      livox_stop_->setEnabled(true);
      livox_start_->setEnabled(true);
      livox_status_->setText("Livox: 応答なし（モータ状態は未確認）");
    });
  }

  void handle_controller_buttons(const std::vector<int32_t> & buttons)
  {
    const auto just_pressed = [this, &buttons](size_t index) {
      return index < buttons.size() && buttons[index] != 0 &&
        (index >= previous_buttons_.size() || previous_buttons_[index] == 0);
    };

    // DualSense mapping (see controller_mapping.txt): face buttons operate the
    // two auxiliary servos; Create is a dedicated motor-off command.
    if (just_pressed(0)) { servo_a_ = 0; publish_servos(); }       // Cross: open
    if (just_pressed(1)) { servo_a_ = 180; publish_servos(); }     // Circle: close
    if (just_pressed(3)) { servo_b_ = 90; publish_servos(); }     // Square: up
    if (just_pressed(2)) { servo_b_ = 180; publish_servos(); }    // Triangle: down
    if (just_pressed(8)) {
      if (enable_button_->isChecked()) {
        enable_button_->setChecked(false);
      } else {
        std_msgs::msg::Bool msg;
        msg.data = false;
        enable_pub_->publish(msg);
      }
    }
    if (just_pressed(11)) reset_pose_button_->click();  // L3: center lift/yaw
    if (just_pressed(9)) set_livox_motor(false);         // Options: stop scanning
    if (just_pressed(12)) set_livox_motor(true);         // R3: resume scanning
    previous_buttons_ = buttons;
  }

  void publish_servos()
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {static_cast<double>(servo_a_), static_cast<double>(servo_b_)};
    servo_pub_->publish(msg);
    status_->setText(QString("追加サーボ: %1° / %2°").arg(servo_a_).arg(servo_b_));
  }

  void publish_lifts()
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = node_->now();
    msg.name = {"pitch_joint_1", "pitch_joint_2", "pitch_joint_3", "pitch_joint_4"};
    msg.position.reserve(lift_sliders_.size());
    for (const auto * slider : lift_sliders_) {
      msg.position.push_back(static_cast<double>(slider->value()) *
        0.017453292519943295);
    }
    msg.name.insert(msg.name.end(),
      {"wheel_joint_1", "wheel_joint_2", "wheel_joint_3", "wheel_joint_4", "wheel_joint_5"});
    msg.position.insert(msg.position.end(), 5, 0.0);
    msg.name.insert(msg.name.end(),
      {"yaw_joint_1", "yaw_joint_2", "yaw_joint_3", "yaw_joint_4"});
    for (const auto * slider : steer_sliders_) {
      msg.position.push_back(static_cast<double>(slider->value()) *
        0.017453292519943295);
    }
    lift_pub_->publish(msg);
  }

  void publish_manual_steering()
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.reserve(steer_sliders_.size());
    for (const auto * slider : steer_sliders_) {
      msg.data.push_back(static_cast<double>(slider->value()) *
        0.017453292519943295);
    }
    manual_steer_pub_->publish(msg);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enable_pub_ =
    node_->create_publisher<std_msgs::msg::Bool>("/snake/hardware/enable", 10);
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr servo_pub_ =
    node_->create_publisher<std_msgs::msg::Float64MultiArray>("/snake/hardware/extra_servos", 10);
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr lift_pub_ =
    node_->create_publisher<sensor_msgs::msg::JointState>("/joint_states_ideal", 10);
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr manual_mode_pub_ =
    node_->create_publisher<std_msgs::msg::Bool>("/snake/hardware/manual_steering_mode", 10);
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr manual_steer_pub_ =
    node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/snake/hardware/manual_steer_angles", 10);
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr livox_client_ =
    node_->create_client<std_srvs::srv::SetBool>("/snake/livox/set_motor");
  uint64_t livox_request_generation_ = 0;
  std::vector<int32_t> previous_buttons_;
  std::array<QSlider *, 4> lift_sliders_{};
  std::array<QSlider *, 4> steer_sliders_{};
  QCheckBox * manual_steer_mode_ = nullptr;
  QTimer * spin_timer_ = nullptr;
  QPushButton * enable_button_ = nullptr;
  QPushButton * reset_pose_button_ = nullptr;
  QLabel * status_ = nullptr;
  QLabel * pose_status_ = nullptr;
  QLabel * livox_status_ = nullptr;
  QPushButton * livox_stop_ = nullptr;
  QPushButton * livox_start_ = nullptr;
  int servo_a_ = 0;
  int servo_b_ = 90;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("snake_control_ui");
  SnakeControlWindow window(node);
  window.show();
  const int result = app.exec();
  node.reset();
  rclcpp::shutdown();
  return result;
}
