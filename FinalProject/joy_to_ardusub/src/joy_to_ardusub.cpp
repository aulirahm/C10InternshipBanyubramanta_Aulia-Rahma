#include "mavros_msgs/msg/manual_control.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
using namespace std::chrono_literals;
class JoyToArduSub : public rclcpp::Node {
public:
  JoyToArduSub() : Node("joy_to_ardusub") {
    // Parameter indeks axis & tombol (sesuaikan dengan `ros2 topic echo /joy`)
    axis_forward_ = declare_parameter<int>("axis_forward", 1);
    axis_lateral_ = declare_parameter<int>("axis_lateral", 0);
    axis_yaw_ = declare_parameter<int>("axis_yaw", 3);
    invert_forward_ = declare_parameter<bool>("invert_forward", false);
    invert_lateral_ = declare_parameter<bool>("invert_lateral", true);
    invert_yaw_ = declare_parameter<bool>("invert_yaw", true);
    invert_throttle_ = declare_parameter<bool>("invert_throttle", false);
    btn_arm_ = declare_parameter<int>("btn_arm", 0);
    btn_disarm_ = declare_parameter<int>("btn_disarm", 1);
    btn_manual_ = declare_parameter<int>("btn_manual", 2);
    btn_up_ = declare_parameter<int>("btn_up", 4);
    btn_down_ = declare_parameter<int>("btn_down", 5);
    throttle_power_ = declare_parameter<double>("throttle_power", 1.0);

    pub_ = create_publisher<mavros_msgs::msg::ManualControl>(
        "/mavros/manual_control/send", 10);
    sub_ = create_subscription<sensor_msgs::msg::Joy>(
        "/joy", 10,
        [this](const sensor_msgs::msg::Joy::SharedPtr msg) { joy_cb(msg); });

    arm_cli_ =
        create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    mode_cli_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");

    // Publish kontinu 20 Hz agar tidak memicu FS_PILOT_TIMEOUT di ArduSub
    timer_ = create_wall_timer(50ms, [this]() { publish_control(); });

    RCLCPP_INFO(get_logger(), "joy_to_ardusub C++ node siap.");
  }

private:
  static float read_axis(const std::vector<float> &axes, int idx, bool invert) {
    if (idx < 0 || static_cast<size_t>(idx) >= axes.size()) {
      return 0.0f;
    }
    return invert ? -axes[idx] : axes[idx];
  }

  static bool read_button(const std::vector<int32_t> &buttons, int idx) {
    if (idx < 0 || static_cast<size_t>(idx) >= buttons.size()) {
      return false;
    }
    return buttons[idx] == 1;
  }

  bool rising_edge(const std::vector<int32_t> &buttons, int idx) const {
    if (idx < 0 || static_cast<size_t>(idx) >= buttons.size() ||
        buttons.size() != prev_buttons_.size()) {
      return false;
    }
    return buttons[idx] == 1 && prev_buttons_[idx] == 0;
  }

  void joy_cb(const sensor_msgs::msg::Joy::SharedPtr msg) {
    const float fwd = read_axis(msg->axes, axis_forward_, invert_forward_);
    const float lat = read_axis(msg->axes, axis_lateral_, invert_lateral_);
    const float yaw = read_axis(msg->axes, axis_yaw_, invert_yaw_);
    const bool up = read_button(msg->buttons, btn_up_);
    const bool down = read_button(msg->buttons, btn_down_);
    const float power = static_cast<float>(std::clamp(throttle_power_, 0.0, 1.0));
    float thr = 0.0f;
    if (up && !down) {
      thr = power;
    } else if (down && !up) {
      thr = -power;
    }
    if (invert_throttle_) {
      thr = -thr;
    }
    x_ = fwd * 1000.0f;
    y_ = lat * 1000.0f;
    r_ = yaw * 1000.0f;
    z_ = 500.0f + (thr * 500.0f); // ArduSub MANUAL_CONTROL: 500 = netral

    if (rising_edge(msg->buttons, btn_arm_)) {
      set_arm(true);
    } else if (rising_edge(msg->buttons, btn_disarm_)) {
      set_mode("MANUAL");
    }

    prev_buttons_ = msg->buttons;
  }

  void publish_control() {
    mavros_msgs::msg::ManualControl out;
    out.x = std::clamp(x_, -1000.0f, 1000.0f);
    out.y = std::clamp(y_, -1000.0f, 1000.0f);
    out.z = std::clamp(z_, 0.0f, 1000.0f);
    out.r = std::clamp(r_, -1000.0f, 1000.0f);
    pub_->publish(out);
  }

  void set_arm(bool arm) {
    if (!arm_cli_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "Service /mavros/cmd/arming belum siap.");
      return;
    }
    auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    req->value = arm;
    arm_cli_->async_send_request(
        req,
        [this, arm](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture
                        future) {
          const auto resp = future.get();
          RCLCPP_INFO(get_logger(), "%s: success=%s, result=%u",
                      arm ? "Arm" : "Disarm", resp->success ? "true" : "false",
                      resp->result);
        });
  }
  void set_mode(const std::string &mode) {
    if (!mode_cli_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "Service /mavros/set_mode belum siap.");
      return;
    }
    auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    req->custom_mode = mode;
    mode_cli_->async_send_request(
        req,
        [this,
         mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
          const auto resp = future.get();
          RCLCPP_INFO(get_logger(), "SetMode(%s): mode_sent=%s", mode.c_str(),
                      resp->mode_sent ? "true" : "false");
        });
  }

  rclcpp::Publisher<mavros_msgs::msg::ManualControl>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_cli_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_cli_;
  rclcpp::TimerBase::SharedPtr timer_;

  int axis_forward_{1};
  int axis_lateral_{0};
  int axis_yaw_{3};

  bool invert_forward_{false};
  bool invert_lateral_{true};
  bool invert_yaw_{true};
  bool invert_throttle_{false};

  int btn_arm_{0};
  int btn_disarm_{1};
  int btn_manual_{2};
  int btn_up_{4};
  int btn_down_{5};
  double throttle_power_{1.0};

  float x_{0.0f};
  float y_{0.0f};
  float z_{500.0f};
  float r_{0.0f};
  std::vector<int32_t> prev_buttons_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyToArduSub>());
  rclcpp::shutdown();
  return 0;
}
