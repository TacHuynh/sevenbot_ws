#ifndef SEVENBOT_SYSTEM_HARDWARE_HPP_
#define SEVENBOT_SYSTEM_HARDWARE_HPP_

#include <vector>
#include <string>
#include <memory>
#include <cmath>
#include <limits>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "libserial/SerialPort.h"

namespace sevenbot_control
{
class SevenBotSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SevenBotSystemHardware)

  // Standard ros2_control methods
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Serial communication object
  LibSerial::SerialPort serial_port_;

  // Parameters from URDF
  std::string serial_port_name_;
  int baud_rate_;

  // Store the state and commands for the robot's joints
  std::vector<double> hw_commands_;
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_forces_; // To store force feedback

  // Helper function to convert radians to 7Bot's 10-bit format
  uint16_t degrees_to_7bot_format(double degrees);
  // Helper function to convert 7Bot's 10-bit format to degrees
  double sevenbot_format_to_degrees(uint16_t raw_val);
};

}  // namespace sevenbot_control

#endif  // SEVENBOT_SYSTEM_HARDWARE_HPP_
