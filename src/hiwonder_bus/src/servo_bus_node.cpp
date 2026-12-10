#include "hiwonder_bus/bus_scheduler.hpp"
#include "hiwonder_bus/servo_bus.hpp"
#include "hiwonder_bus/msg/servo_state.hpp"
#include "hiwonder_bus/srv/get_servo_states.hpp"
#include "hiwonder_bus/srv/set_servo_target.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace {

constexpr std::size_t kServoCount = 12u;
constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;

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
    const std::string port = this->declare_parameter<std::string>("port", "/dev/ttyTHS1");
    const int baud_rate = this->declare_parameter<int>("baud_rate", 500000);
    const double publish_rate_hz = this->declare_parameter<double>("publish_rate_hz", 20.0);

    for (std::uint8_t servo_id = 1; servo_id <= 12; ++servo_id) {
      scheduler_.add_channel(servo_id);
    }

    if (!servo_bus_.open(port, baud_rate)) {
      RCLCPP_ERROR(this->get_logger(), "Unable to open servo bus port '%s' at %d baud.",
                   port.c_str(), baud_rate);
    }

    joint_state_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
        "servo_joint_states", 10);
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

    joint_names_ = make_joint_names();
    RCLCPP_INFO(this->get_logger(), "Servo bus ROS2 node initialized on %s.",
                port.c_str());
  }

 private:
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
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<hiwonder_bus::srv::SetServoTarget>::SharedPtr set_servo_target_service_;
  rclcpp::Service<hiwonder_bus::srv::GetServoStates>::SharedPtr get_servo_states_service_;
  std::array<std::string, kServoCount> joint_names_{};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ServoBusNode>());
  rclcpp::shutdown();
  return 0;
}
