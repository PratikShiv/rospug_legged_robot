#include "hiwonder_bus/bus_scheduler.hpp"
#include "hiwonder_bus/servo_bus.hpp"
#include "hiwonder_bus/msg/servo_state.hpp"
#include "hiwonder_bus/srv/get_servo_states.hpp"
#include "hiwonder_bus/srv/set_servo_target.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr std::size_t kServoCount = 12u;
constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;

void append_float(std::vector<std::uint8_t>* payload, float value) {
  static_assert(sizeof(float) == sizeof(std::uint32_t));
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  for (std::size_t shift = 0; shift < 32; shift += 8) {
    payload->push_back(static_cast<std::uint8_t>((bits >> shift) & 0xFFu));
  }
}

double round_to_two_decimals(double value) {
  return std::round(value * 100.0) / 100.0;
}

std::array<std::string, kServoCount> make_joint_names() {
  std::array<std::string, kServoCount> names{};
  for (std::size_t i = 0; i < kServoCount; ++i) {
    names[i] = "servo_" + std::to_string(i + 1u);
  }
  return names;
}

}  // namespace

class ServoBusNode : public rclcpp::Node {
 public:
  ServoBusNode()
      : Node("hiwonder_bus_node"),
        serial_transport_(),
        servo_bus_(serial_transport_),
        scheduler_(servo_bus_) {
    port_ = this->declare_parameter<std::string>("port", "/dev/ttyTHS1");
    const int baud_rate = this->declare_parameter<int>("baud_rate", 500000);
    const double publish_rate_hz = this->declare_parameter<double>("publish_rate_hz", 20.0);
    const double battery_warn_v = this->declare_parameter<double>("battery_warn_v", 10.5);

    for (std::uint8_t servo_id = 1; servo_id <= 12; ++servo_id) {
      scheduler_.add_channel(servo_id);
    }

    if (!servo_bus_.open(port_, baud_rate)) {
      RCLCPP_ERROR(this->get_logger(), "Unable to open servo bus port '%s' at %d baud.",
                   port_.c_str(), baud_rate);
    } else {
      initialize_mcu();
    }

    joint_state_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
        "servo_joint_states", 10);
    diagnostics_publisher_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10);
    battery_warn_v_ = battery_warn_v;
    diagnostics_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&ServoBusNode::publish_mcu_diagnostics, this));
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / publish_rate_hz)),
        std::bind(&ServoBusNode::publish_all_states, this));

    set_servo_target_service_ = this->create_service<hiwonder_bus::srv::SetServoTarget>(
        "set_servo_target",
        std::bind(&ServoBusNode::handle_set_servo_target, this,
                  std::placeholders::_1, std::placeholders::_2));

    get_servo_states_service_ = this->create_service<hiwonder_bus::srv::GetServoStates>(
        "get_servo_states",
        std::bind(&ServoBusNode::handle_get_servo_states, this,
                  std::placeholders::_1, std::placeholders::_2));

    stand_up_service_ = this->create_service<std_srvs::srv::Trigger>(
        "stand_up",
        std::bind(&ServoBusNode::handle_stand_up, this,
                  std::placeholders::_1, std::placeholders::_2));
    sit_down_service_ = this->create_service<std_srvs::srv::Trigger>(
        "sit_down",
        std::bind(&ServoBusNode::handle_sit_down, this,
                  std::placeholders::_1, std::placeholders::_2));

    joint_names_ = make_joint_names();
    RCLCPP_INFO(this->get_logger(), "Servo bus ROS2 node initialized on %s.",
                port_.c_str());
  }

 private:
  void initialize_mcu() {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    const std::vector<std::uint8_t> set_robot_type{0x15u, 0x01u};
    std::vector<std::uint8_t> stop_motors{0x01u, 0x04u};
    for (std::uint8_t motor_id = 0; motor_id < 4; ++motor_id) {
      stop_motors.push_back(motor_id);
      append_float(&stop_motors, 0.0f);
    }

    if (!servo_bus_.send_command(
            static_cast<std::uint8_t>(hiwonder_bus::Function::Kinematics),
            set_robot_type)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to select ROSpug robot type on MCU.");
      return;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    if (!servo_bus_.send_command(
            static_cast<std::uint8_t>(hiwonder_bus::Function::Motor),
            stop_motors)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to send zero-speed commands to MCU motors.");
      return;
    }
    RCLCPP_INFO(this->get_logger(), "MCU initialized for ROSpug; motor speeds set to zero.");
  }

  void handle_stand_up(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      const std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!servo_bus_.is_open()) {
      response->success = false;
      response->message = "servo bus is not open";
      return;
    }

    const auto function = static_cast<std::uint8_t>(hiwonder_bus::Function::Kinematics);
    std::vector<std::uint8_t> stop_command{0x0Fu};
    append_float(&stop_command, 0.0f);

    std::vector<std::uint8_t> gait_command{0x0Bu};
    append_float(&gait_command, 0.2f);
    append_float(&gait_command, 0.18f);
    append_float(&gait_command, 0.02f);
    append_float(&gait_command, 0.04f);

    std::vector<std::uint8_t> pose_command{0x09u};
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, -0.13f);
    append_float(&pose_command, 0.005f);
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, 0.5f);

    if (!servo_bus_.send_command(function, stop_command) ||
        !servo_bus_.send_command(function, gait_command) ||
        !servo_bus_.send_command(function, pose_command)) {
      response->success = false;
      response->message = "failed to write the stand-up command sequence";
      RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
      return;
    }

    response->success = true;
    response->message = "stand-up sequence sent; pose motion duration is 0.5 seconds";
    RCLCPP_WARN(this->get_logger(), "Stand-up command sent to the MCU.");
  }

  void handle_sit_down(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      const std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    if (!servo_bus_.is_open()) {
      response->success = false;
      response->message = "servo bus is not open";
      return;
    }

    const auto function = static_cast<std::uint8_t>(hiwonder_bus::Function::Kinematics);
    std::vector<std::uint8_t> stop_command{0x0Fu};
    append_float(&stop_command, 0.0f);

    std::vector<std::uint8_t> pose_command{0x09u};
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, -0.10f);
    append_float(&pose_command, 0.005f);
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, 0.0f);
    append_float(&pose_command, 3.0f);

    if (!servo_bus_.send_command(function, stop_command) ||
        !servo_bus_.send_command(function, pose_command)) {
      response->success = false;
      response->message = "failed to write the sit-down command sequence";
      RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
      return;
    }

    response->success = true;
    response->message = "slow sit-down pose sent; transition duration is 3 seconds";
    RCLCPP_WARN(this->get_logger(), "Slow sit-down command sent to the MCU.");
  }

  void publish_all_states() {
    scheduler_.refresh_state();
    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = this->now();
    joint_state.name.assign(joint_names_.begin(), joint_names_.end());
    joint_state.position.resize(kServoCount, 0.0);
    joint_state.velocity.resize(kServoCount, 0.0);
    joint_state.effort.resize(kServoCount, 0.0);

    const auto& channels = scheduler_.channels();
    for (std::size_t i = 0; i < channels.size(); ++i) {
      const auto& channel = channels[i];
      const std::size_t index = static_cast<std::size_t>(channel.id - 1u);
      if (index < kServoCount) {
        joint_state.position[index] = channel.feedback_valid
                                          ? round_to_two_decimals(
                                                channel.current_radians * kRadiansToDegrees)
                                          : std::numeric_limits<double>::quiet_NaN();
        joint_state.velocity[index] = channel.feedback_valid
                                          ? round_to_two_decimals(
                                                channel.velocity_radians_per_second *
                                                kRadiansToDegrees)
                                          : std::numeric_limits<double>::quiet_NaN();
      }
    }

    joint_state_publisher_->publish(joint_state);
  }

  void publish_mcu_diagnostics() {
    diagnostic_msgs::msg::DiagnosticArray diagnostics;
    diagnostics.header.stamp = this->now();

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "mcu_bridge: MCU link";
    status.hardware_id = "at32 " + port_;

    double battery_voltage = 0.0;
    if (servo_bus_.battery_voltage(&battery_voltage)) {
      status.level = battery_voltage < battery_warn_v_
                         ? diagnostic_msgs::msg::DiagnosticStatus::WARN
                         : diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = battery_voltage < battery_warn_v_ ? "battery low" : "MCU link active";
      diagnostic_msgs::msg::KeyValue battery;
      battery.key = "battery_V";
      battery.value = std::to_string(battery_voltage);
      status.values.push_back(battery);
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "waiting for a fresh MCU battery report";
      diagnostic_msgs::msg::KeyValue battery;
      battery.key = "battery_V";
      battery.value = "none";
      status.values.push_back(battery);
    }

    diagnostics.status.push_back(status);
    diagnostics_publisher_->publish(diagnostics);
  }

  void handle_set_servo_target(
      const std::shared_ptr<hiwonder_bus::srv::SetServoTarget::Request> request,
      const std::shared_ptr<hiwonder_bus::srv::SetServoTarget::Response> response) {
    if (!servo_bus_.is_open()) {
      response->success = false;
      response->message = "servo bus not open";
      return;
    }

    if (request->servo_id == 0 || request->servo_id > 12) {
      response->success = false;
      response->message = "servo_id must be between 1 and 12";
      return;
    }

    scheduler_.set_target_radians(request->servo_id, request->target_rad);
    const bool ok = servo_bus_.set_servo_target_radians(
        request->servo_id, request->target_rad, static_cast<std::uint16_t>(request->duration_ms));

    response->success = ok;
    response->message = ok ? "target sent" : "write timed out";
  }

  void handle_get_servo_states(
      const std::shared_ptr<hiwonder_bus::srv::GetServoStates::Request>,
      const std::shared_ptr<hiwonder_bus::srv::GetServoStates::Response> response) {
    scheduler_.refresh_state();
    const auto& channels = scheduler_.channels();
    response->states.resize(channels.size());

    for (std::size_t i = 0; i < channels.size(); ++i) {
      hiwonder_bus::msg::ServoState state;
      state.id = channels[i].id;
      state.position_rad = channels[i].current_radians;
      state.counts = channels[i].current_counts;
      state.timeouts = channels[i].timeouts;
      state.crc_errors = static_cast<std::uint32_t>(servo_bus_.stats().crc_errors);
      state.healthy = channels[i].healthy();
      state.feedback_valid = channels[i].feedback_valid;
      response->states[i] = state;
    }
  }

  hiwonder_bus::SerialTransport serial_transport_;
  hiwonder_bus::ServoBus servo_bus_;
  hiwonder_bus::BusScheduler scheduler_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::Service<hiwonder_bus::srv::SetServoTarget>::SharedPtr set_servo_target_service_;
  rclcpp::Service<hiwonder_bus::srv::GetServoStates>::SharedPtr get_servo_states_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stand_up_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr sit_down_service_;
  std::array<std::string, kServoCount> joint_names_{};
  std::string port_;
  double battery_warn_v_ = 10.5;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ServoBusNode>());
  rclcpp::shutdown();
  return 0;
}
