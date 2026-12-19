// Package : controller
// Node    : controller_node
//
// Membaca input joystick Xbox (sensor_msgs/Joy dari package `joy`) dan
// mengirim perintah gerak AUV/ROV ke topic /cmd_vel (geometry_msgs/Twist).
//
// Pemetaan ke Twist (REP-103: x maju, y kiri, z atas):
//   x     -> linear.x   (surge, maju/mundur)
//   y     -> linear.y   (sway, geser kiri/kanan)
//   depth -> linear.z   (heave, naik/turun)
//   yaw   -> angular.z  (putar kiri/kanan)
//   pitch -> angular.y  (tambahan)
//   roll  -> angular.x  (tambahan)
// Nilai dinormalisasi -1.0 .. 1.0 (dikali parameter scale_*).
//
// Fitur tambahan:
//   - Arming/disarming  -> topic /arming       (std_msgs/Bool)
//   - Mode kendali      -> topic /control_mode (std_msgs/String)
//   - Failsafe: jika /joy berhenti masuk, /cmd_vel dikirim nol.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace controller {

class ControllerNode : public rclcpp::Node {
public:
  ControllerNode() : Node("controller_node") {
    // ---- Mapping axis joystick (default: Xbox, driver xpad Linux) ----
    axis_x_ = declare_int("axis_x", 1);         // stick kiri vertikal
    axis_y_ = declare_int("axis_y", 0);         // stick kiri horizontal
    axis_depth_ = declare_int("axis_depth", 4); // stick kanan vertikal
    axis_yaw_ = declare_int("axis_yaw", 3);     // stick kanan horizontal
    axis_pitch_ = declare_int("axis_pitch", 7); // D-pad atas/bawah

    // ---- Mapping tombol ----
    button_roll_left_ = declare_int("button_roll_left", 4);   // LB
    button_roll_right_ = declare_int("button_roll_right", 5); // RB
    button_disarm_ = declare_int("button_disarm", 6);         // Back / View
    button_arm_ = declare_int("button_arm", 7);               // Start / Menu
    button_mode_ = declare_int("button_mode", 3);             // Y

    // ---- Skala output ----
    scale_x_ = declare_parameter<double>("scale_x", 1.0);
    scale_y_ = declare_parameter<double>("scale_y", 1.0);
    scale_depth_ = declare_parameter<double>("scale_depth", 1.0);
    scale_yaw_ = declare_parameter<double>("scale_yaw", 1.0);
    scale_pitch_ = declare_parameter<double>("scale_pitch", 1.0);
    scale_roll_ = declare_parameter<double>("scale_roll", 1.0);

    // ---- Perilaku ----
    deadzone_ = declare_parameter<double>("deadzone", 0.08);
    publish_rate_ = declare_parameter<double>("publish_rate", 20.0);
    joy_timeout_ =
        declare_parameter<double>("joy_timeout", 0.5); // detik, 0 = nonaktif
    require_arm_ = declare_parameter<bool>("require_arm", true);

    deadzone_ = std::clamp(deadzone_, 0.0, 0.95);
    if (publish_rate_ <= 0.0) {
      publish_rate_ = 20.0;
    }

    // ---- Publisher & subscriber ----
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

    auto latched_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    arm_pub_ = create_publisher<std_msgs::msg::Bool>("arming", latched_qos);
    mode_pub_ =
        create_publisher<std_msgs::msg::String>("control_mode", latched_qos);

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10,
        [this](const sensor_msgs::msg::Joy &msg) { joy_callback(msg); });

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / publish_rate_));
    timer_ = create_wall_timer(period, [this]() { publish_cmd(); });

    // Status awal: disarmed + mode pertama
    publish_arm_state();
    publish_mode();

    RCLCPP_INFO(get_logger(),
                "controller_node siap. Mendengarkan /joy, mengirim ke /cmd_vel "
                "(%.0f Hz).",
                publish_rate_);
    if (require_arm_) {
      RCLCPP_INFO(
          get_logger(),
          "Status: DISARMED. Tekan tombol Start untuk ARM, Back untuk DISARM.");
    }
  }

private:
  using Clock = std::chrono::steady_clock;

  int declare_int(const std::string &name, int default_value) {
    return static_cast<int>(declare_parameter<int64_t>(name, default_value));
  }

  static double get_axis(const sensor_msgs::msg::Joy &msg, int index) {
    if (index < 0 || static_cast<size_t>(index) >= msg.axes.size()) {
      return 0.0;
    }
    return static_cast<double>(msg.axes[static_cast<size_t>(index)]);
  }

  static bool get_button(const sensor_msgs::msg::Joy &msg, int index) {
    if (index < 0 || static_cast<size_t>(index) >= msg.buttons.size()) {
      return false;
    }
    return msg.buttons[static_cast<size_t>(index)] != 0;
  }

  // true hanya pada saat tombol baru ditekan (rising edge)
  bool just_pressed(const sensor_msgs::msg::Joy &msg, int index) const {
    return get_button(msg, index) && !get_button(prev_joy_, index);
  }

  // Deadzone dengan rescale agar output tetap mulus dari 0 sampai 1
  double apply_deadzone(double value) const {
    const double magnitude = std::fabs(value);
    if (magnitude < deadzone_) {
      return 0.0;
    }
    const double scaled = (magnitude - deadzone_) / (1.0 - deadzone_);
    return std::copysign(std::min(scaled, 1.0), value);
  }

  void joy_callback(const sensor_msgs::msg::Joy &msg) {
    last_joy_ = msg;
    last_joy_time_ = Clock::now();
    has_joy_ = true;

    if (just_pressed(msg, button_arm_)) {
      set_armed(true);
    }
    // Disarm diproses setelah arm, jadi disarm menang jika keduanya ditekan.
    if (just_pressed(msg, button_disarm_)) {
      set_armed(false);
    }
    if (just_pressed(msg, button_mode_)) {
      mode_index_ = (mode_index_ + 1) % modes_.size();
      publish_mode();
      RCLCPP_INFO(get_logger(), "Mode kendali: %s",
                  modes_[mode_index_].c_str());
    }

    prev_joy_ = msg;
  }

  void publish_cmd() {
    geometry_msgs::msg::Twist cmd; // semua field default 0.0

    const double age =
        std::chrono::duration<double>(Clock::now() - last_joy_time_).count();
    const bool joy_ok =
        has_joy_ && (joy_timeout_ <= 0.0 || age <= joy_timeout_);

    if (has_joy_ && !joy_ok && !timeout_warned_) {
      RCLCPP_WARN(get_logger(),
                  "Tidak ada data /joy, /cmd_vel diset nol (failsafe).");
      timeout_warned_ = true;
    } else if (joy_ok) {
      timeout_warned_ = false;
    }

    if (joy_ok && (armed_ || !require_arm_)) {
      cmd.linear.x = scale_x_ * apply_deadzone(get_axis(last_joy_, axis_x_));
      cmd.linear.y = scale_y_ * apply_deadzone(get_axis(last_joy_, axis_y_));
      cmd.linear.z =
          scale_depth_ * apply_deadzone(get_axis(last_joy_, axis_depth_));
      cmd.angular.z =
          scale_yaw_ * apply_deadzone(get_axis(last_joy_, axis_yaw_));

      cmd.angular.y = scale_pitch_ * get_axis(last_joy_, axis_pitch_);
      const double roll_right =
          get_button(last_joy_, button_roll_right_) ? 1.0 : 0.0;
      const double roll_left =
          get_button(last_joy_, button_roll_left_) ? 1.0 : 0.0;
      cmd.angular.x = scale_roll_ * (roll_right - roll_left);
    }

    cmd_pub_->publish(cmd);
  }

  void set_armed(bool armed) {
    armed_ = armed;
    publish_arm_state();
    RCLCPP_INFO(get_logger(), "Status: %s", armed_ ? "ARMED" : "DISARMED");
  }

  void publish_arm_state() {
    std_msgs::msg::Bool msg;
    msg.data = armed_;
    arm_pub_->publish(msg);
  }

  void publish_mode() {
    std_msgs::msg::String msg;
    msg.data = modes_[mode_index_];
    mode_pub_->publish(msg);
  }

  // Parameter
  int axis_x_, axis_y_, axis_depth_, axis_yaw_, axis_pitch_;
  int button_roll_left_, button_roll_right_, button_disarm_, button_arm_,
      button_mode_;
  double scale_x_, scale_y_, scale_depth_, scale_yaw_, scale_pitch_,
      scale_roll_;
  double deadzone_, publish_rate_, joy_timeout_;
  bool require_arm_;

  // State
  sensor_msgs::msg::Joy last_joy_;
  sensor_msgs::msg::Joy prev_joy_;
  Clock::time_point last_joy_time_{};
  bool has_joy_{false};
  bool timeout_warned_{false};
  bool armed_{false};
  const std::vector<std::string> modes_{"MANUAL", "STABILIZE", "DEPTH_HOLD"};
  size_t mode_index_{0};

  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arm_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace controller

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<controller::ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
