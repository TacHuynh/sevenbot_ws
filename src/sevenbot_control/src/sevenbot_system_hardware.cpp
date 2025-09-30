#include "sevenbot_control/sevenbot_system_hardware.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <sstream>
#include <iomanip>

namespace sevenbot_control
{

// Add a static counter for the heartbeat
static int write_loop_counter = 0;

// Helper function to format a byte vector into a hex string for logging
std::string to_hex_string(const std::vector<uint8_t>& data)
{
    std::stringstream ss;
    ss << std::hex << std::setfill('0');
    for (const auto& byte : data)
    {
        ss << "0x" << std::setw(2) << static_cast<int>(byte) << " ";
    }
    return ss.str();
}

// Helper function implementations
uint16_t SevenBotSystemHardware::degrees_to_7bot_format(double degrees)
{
    degrees = std::max(0.0, std::min(180.0, degrees));
    return static_cast<uint16_t>((degrees / 180.0) * 1000.0);
}

double SevenBotSystemHardware::sevenbot_format_to_degrees(uint16_t raw_val)
{
    return (static_cast<double>(raw_val) / 1000.0) * 180.0;
}

hardware_interface::CallbackReturn SevenBotSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  serial_port_name_ = info_.hardware_parameters["serial_port"];
  
  const size_t num_joints = info_.joints.size();
  hw_positions_.resize(num_joints, 0.0);
  hw_velocities_.resize(num_joints, 0.0);
  hw_forces_.resize(num_joints, 0.0);
  hw_commands_.resize(num_joints, 0.0);

  RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Successfully initialized 7Bot hardware interface.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> SevenBotSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "force", &hw_forces_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> SevenBotSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]));
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn SevenBotSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Activating 7Bot hardware interface on port %s...", serial_port_name_.c_str());
  try
  {
    serial_port_.Open(serial_port_name_);
    serial_port_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
    serial_port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
    serial_port_.SetParity(LibSerial::Parity::PARITY_NONE);
    serial_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
  }
  catch (const std::exception & e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("SevenBotSystemHardware"), "Failed to open serial port '%s': %s", serial_port_name_.c_str(), e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "7Bot hardware interface activated successfully.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SevenBotSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Deactivating 7Bot hardware interface...");
  if (serial_port_.IsOpen())
  {
    serial_port_.Close();
  }
  RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "7Bot hardware interface deactivated successfully.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type SevenBotSystemHardware::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
    if (!serial_port_.IsDataAvailable())
    {
        return hardware_interface::return_type::OK;
    }

    std::vector<uint8_t> buffer;
    try
    {
        serial_port_.Read(buffer, 17, 100); 
    }
    catch (const LibSerial::ReadTimeout&)
    {
        RCLCPP_WARN(rclcpp::get_logger("SevenBotSystemHardware"), "Timeout reading from serial port.");
        return hardware_interface::return_type::OK;
    }

    RCLCPP_DEBUG(rclcpp::get_logger("SevenBotSystemHardware"), "Read packet: %s", to_hex_string(buffer).c_str());

    if (buffer.size() == 17 && buffer[0] == 0xFE && buffer[1] == 0xF9)
    {
        for (int i = 0; i < 7; ++i)
        {
            uint8_t high_byte = buffer[2 + i * 2];
            uint8_t low_byte = buffer[3 + i * 2];

            uint16_t raw_position = (static_cast<uint16_t>(high_byte & 0x07) << 7) | (low_byte & 0x7F);
            double new_position_deg = sevenbot_format_to_degrees(raw_position);
            double new_position_rad = new_position_deg * M_PI / 180.0;

            if (period.seconds() > 0) {
                hw_velocities_[i] = (new_position_rad - hw_positions_[i]) / period.seconds();
            }
            hw_positions_[i] = new_position_rad;

            int force_direction = (high_byte & 0x40) ? -1 : 1;
            int force_level = (high_byte >> 3) & 0x07;
            hw_forces_[i] = force_direction * force_level;
            
            RCLCPP_DEBUG(rclcpp::get_logger("SevenBotSystemHardware"), "Joint %d | Pos: %.2f rad | Force: %f", i, hw_positions_[i], hw_forces_[i]);
        }
    }
    else
    {
        RCLCPP_WARN(rclcpp::get_logger("SevenBotSystemHardware"), "Invalid feedback packet received.");
    }
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type SevenBotSystemHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  // Heartbeat log to confirm the write loop is active
  // if (write_loop_counter++ % 100 == 0)
  // {
  //     RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Write loop is running (count: %d)...", write_loop_counter);
  // }

  std::vector<uint8_t> command_packet(16);
  command_packet[0] = 0xFE;
  command_packet[1] = 0xF9;

  for (uint i = 0; i < 7; ++i)
  {
      double command_deg = hw_commands_[i] * 180.0 / M_PI;
      uint16_t position_data = degrees_to_7bot_format(command_deg);

      command_packet[2 + i * 2] = (position_data >> 7) & 0x07;
      command_packet[3 + i * 2] = position_data & 0x7F;
  }

  RCLCPP_DEBUG(rclcpp::get_logger("SevenBotSystemHardware"), "Write packet: %s", to_hex_string(command_packet).c_str());

  try
  {
    serial_port_.Write(command_packet);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("SevenBotSystemHardware"), "Failed to write to serial port: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

}

PLUGINLIB_EXPORT_CLASS(
  sevenbot_control::SevenBotSystemHardware,
  hardware_interface::SystemInterface
)




// #include "sevenbot_control/sevenbot_system_hardware.hpp"
// #include "hardware_interface/types/hardware_interface_type_values.hpp"
// #include "rclcpp/rclcpp.hpp"
// #include <pluginlib/class_list_macros.hpp>
// #include <sstream>
// #include <iomanip>

// namespace sevenbot_control
// {

// // Helper function to format a byte vector into a hex string for logging
// std::string to_hex_string(const std::vector<uint8_t>& data)
// {
//     std::stringstream ss;
//     ss << std::hex << std::setfill('0');
//     for (const auto& byte : data)
//     {
//         ss << "0x" << std::setw(2) << static_cast<int>(byte) << " ";
//     }
//     return ss.str();
// }

// // Helper function implementations
// uint16_t SevenBotSystemHardware::degrees_to_7bot_format(double degrees)
// {
//     degrees = std::max(0.0, std::min(180.0, degrees));
//     return static_cast<uint16_t>((degrees / 180.0) * 1000.0);
// }

// double SevenBotSystemHardware::sevenbot_format_to_degrees(uint16_t raw_val)
// {
//     return (static_cast<double>(raw_val) / 1000.0) * 180.0;
// }

// hardware_interface::CallbackReturn SevenBotSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
// {
//   if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
//   {
//     return hardware_interface::CallbackReturn::ERROR;
//   }

//   serial_port_name_ = info_.hardware_parameters["serial_port"];
  
//   const size_t num_joints = info_.joints.size();
//   hw_positions_.resize(num_joints, 0.0);
//   hw_velocities_.resize(num_joints, 0.0);
//   hw_forces_.resize(num_joints, 0.0);
//   hw_commands_.resize(num_joints, 0.0);

//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Successfully initialized 7Bot hardware interface.");
//   return hardware_interface::CallbackReturn::SUCCESS;
// }

// std::vector<hardware_interface::StateInterface> SevenBotSystemHardware::export_state_interfaces()
// {
//   std::vector<hardware_interface::StateInterface> state_interfaces;
//   for (uint i = 0; i < info_.joints.size(); i++)
//   {
//     state_interfaces.emplace_back(hardware_interface::StateInterface(
//       info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
//     state_interfaces.emplace_back(hardware_interface::StateInterface(
//       info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
//     state_interfaces.emplace_back(hardware_interface::StateInterface(
//       info_.joints[i].name, "force", &hw_forces_[i]));
//   }
//   return state_interfaces;
// }

// std::vector<hardware_interface::CommandInterface> SevenBotSystemHardware::export_command_interfaces()
// {
//   std::vector<hardware_interface::CommandInterface> command_interfaces;
//   for (uint i = 0; i < info_.joints.size(); i++)
//   {
//     command_interfaces.emplace_back(hardware_interface::CommandInterface(
//       info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]));
//   }
//   return command_interfaces;
// }

// hardware_interface::CallbackReturn SevenBotSystemHardware::on_activate(const rclcpp_lifecycle::State &)
// {
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Activating 7Bot hardware interface on port %s...", serial_port_name_.c_str());
//   try
//   {
//     serial_port_.Open(serial_port_name_);
//     serial_port_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
//     serial_port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
//     serial_port_.SetParity(LibSerial::Parity::PARITY_NONE);
//     serial_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
//   }
//   catch (const std::exception & e)
//   {
//     RCLCPP_FATAL(rclcpp::get_logger("SevenBotSystemHardware"), "Failed to open serial port '%s': %s", serial_port_name_.c_str(), e.what());
//     return hardware_interface::CallbackReturn::ERROR;
//   }
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "7Bot hardware interface activated successfully.");
//   return hardware_interface::CallbackReturn::SUCCESS;
// }

// hardware_interface::CallbackReturn SevenBotSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
// {
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Deactivating 7Bot hardware interface...");
//   if (serial_port_.IsOpen())
//   {
//     serial_port_.Close();
//   }
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "7Bot hardware interface deactivated successfully.");
//   return hardware_interface::CallbackReturn::SUCCESS;
// }

// hardware_interface::return_type SevenBotSystemHardware::read(const rclcpp::Time &, const rclcpp::Duration & period)
// {
//     if (!serial_port_.IsDataAvailable())
//     {
//         return hardware_interface::return_type::OK;
//     }

//     std::vector<uint8_t> buffer;
//     try
//     {
//         serial_port_.Read(buffer, 17, 100); 
//     }
//     catch (const LibSerial::ReadTimeout&)
//     {
//         RCLCPP_WARN(rclcpp::get_logger("SevenBotSystemHardware"), "Timeout reading from serial port.");
//         return hardware_interface::return_type::OK;
//     }

//     RCLCPP_DEBUG(rclcpp::get_logger("SevenBotSystemHardware"), "Read packet: %s", to_hex_string(buffer).c_str());

//     if (buffer.size() == 17 && buffer[0] == 0xFE && buffer[1] == 0xF9)
//     {
//         for (int i = 0; i < 7; ++i)
//         {
//             uint8_t high_byte = buffer[2 + i * 2];
//             uint8_t low_byte = buffer[3 + i * 2];

//             uint16_t raw_position = (static_cast<uint16_t>(high_byte & 0x07) << 7) | (low_byte & 0x7F);
//             double new_position_deg = sevenbot_format_to_degrees(raw_position);
//             double new_position_rad = new_position_deg * M_PI / 180.0;

//             if (period.seconds() > 0) {
//                 hw_velocities_[i] = (new_position_rad - hw_positions_[i]) / period.seconds();
//             }
//             hw_positions_[i] = new_position_rad;

//             int force_direction = (high_byte & 0x40) ? -1 : 1;
//             int force_level = (high_byte >> 3) & 0x07;
//             hw_forces_[i] = force_direction * force_level;
            
//             RCLCPP_DEBUG(rclcpp::get_logger("SevenBotSystemHardware"), "Joint %d | Pos: %.2f rad | Force: %f", i, hw_positions_[i], hw_forces_[i]);
//         }
//     }
//     else
//     {
//         RCLCPP_WARN(rclcpp::get_logger("SevenBotSystemHardware"), "Invalid feedback packet received.");
//     }
//     return hardware_interface::return_type::OK;
// }

// hardware_interface::return_type SevenBotSystemHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
// {
//   std::vector<uint8_t> command_packet(16);
//   command_packet[0] = 0xFE;
//   command_packet[1] = 0xF9;

//   for (uint i = 0; i < 7; ++i)
//   {
//       double command_deg = hw_commands_[i] * 180.0 / M_PI;
//       uint16_t position_data = degrees_to_7bot_format(command_deg);

//       command_packet[2 + i * 2] = (position_data >> 7) & 0x07;
//       command_packet[3 + i * 2] = position_data & 0x7F;
//   }

//   RCLCPP_DEBUG(rclcpp::get_logger("SevenBotSystemHardware"), "Write packet: %s", to_hex_string(command_packet).c_str());

//   try
//   {
//     serial_port_.Write(command_packet);
//   }
//   catch (const std::exception& e)
//   {
//     RCLCPP_ERROR(rclcpp::get_logger("SevenBotSystemHardware"), "Failed to write to serial port: %s", e.what());
//     return hardware_interface::return_type::ERROR;
//   }

//   return hardware_interface::return_type::OK;
// }

// }

// PLUGINLIB_EXPORT_CLASS(
//   sevenbot_control::SevenBotSystemHardware,
//   hardware_interface::SystemInterface
// )






// #include "sevenbot_control/sevenbot_system_hardware.hpp"
// #include "hardware_interface/types/hardware_interface_type_values.hpp"
// #include "rclcpp/rclcpp.hpp"
// #include <pluginlib/class_list_macros.hpp>

// namespace sevenbot_control
// {

// // Helper function implementations
// uint16_t SevenBotSystemHardware::degrees_to_7bot_format(double degrees)
// {
//     // Clamp the value between 0 and 180
//     degrees = std::max(0.0, std::min(180.0, degrees));
//     return static_cast<uint16_t>((degrees / 180.0) * 1000.0);
// }

// double SevenBotSystemHardware::sevenbot_format_to_degrees(uint16_t raw_val)
// {
//     return (static_cast<double>(raw_val) / 1000.0) * 180.0;
// }


// hardware_interface::CallbackReturn SevenBotSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
// {
//   if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
//   {
//     return hardware_interface::CallbackReturn::ERROR;
//   }

//   // Get serial port and baud rate from URDF
//   serial_port_name_ = info_.hardware_parameters["serial_port"];
//   baud_rate_ = std::stoi(info_.hardware_parameters["baud_rate"]);

//   // Initialize hardware state and command vectors
//   const size_t num_joints = info_.joints.size();
//   hw_positions_.resize(num_joints, 0.0);
//   hw_velocities_.resize(num_joints, 0.0);
//   hw_forces_.resize(num_joints, 0.0);
//   hw_commands_.resize(num_joints, 0.0);

//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Successfully initialized 7Bot hardware interface.");
//   return hardware_interface::CallbackReturn::SUCCESS;
// }

// std::vector<hardware_interface::StateInterface> SevenBotSystemHardware::export_state_interfaces()
// {
//   std::vector<hardware_interface::StateInterface> state_interfaces;
//   for (uint i = 0; i < info_.joints.size(); i++)
//   {
//     state_interfaces.emplace_back(hardware_interface::StateInterface(
//       info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
//     state_interfaces.emplace_back(hardware_interface::StateInterface(
//       info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
//     // You can also export force if needed by controllers
//     state_interfaces.emplace_back(hardware_interface::StateInterface(
//       info_.joints[i].name, "force", &hw_forces_[i]));
//   }
//   return state_interfaces;
// }

// std::vector<hardware_interface::CommandInterface> SevenBotSystemHardware::export_command_interfaces()
// {
//   std::vector<hardware_interface::CommandInterface> command_interfaces;
//   for (uint i = 0; i < info_.joints.size(); i++)
//   {
//     command_interfaces.emplace_back(hardware_interface::CommandInterface(
//       info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]));
//   }
//   return command_interfaces;
// }

// hardware_interface::CallbackReturn SevenBotSystemHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
// {
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Activating 7Bot hardware interface...");
//   try
//   {
//     serial_port_.Open(serial_port_name_);
//     // serial_port_.SetBaudRate(static_cast<LibSerial::BaudRate>(baud_rate_));
//     serial_port_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
//     serial_port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
//     serial_port_.SetParity(LibSerial::Parity::PARITY_NONE);
//     serial_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
//   }
//   catch (const std::exception & e)
//   {
//     RCLCPP_FATAL(rclcpp::get_logger("SevenBotSystemHardware"), "Failed to open serial port '%s': %s", serial_port_name_.c_str(), e.what());
//     return hardware_interface::CallbackReturn::ERROR;
//   }
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "7Bot hardware interface activated successfully.");
//   return hardware_interface::CallbackReturn::SUCCESS;
// }

// hardware_interface::CallbackReturn SevenBotSystemHardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
// {
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "Deactivating 7Bot hardware interface...");
//   if (serial_port_.IsOpen())
//   {
//     serial_port_.Close();
//   }
//   RCLCPP_INFO(rclcpp::get_logger("SevenBotSystemHardware"), "7Bot hardware interface deactivated successfully.");
//   return hardware_interface::CallbackReturn::SUCCESS;
// }

// hardware_interface::return_type SevenBotSystemHardware::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
// {
//     if (serial_port_.IsDataAvailable())
//     {
//         std::vector<uint8_t> buffer;
//         try
//         {
//             // The feedback packet is 17 bytes long according to the doc (including converge flag)
//             serial_port_.Read(buffer, 17, 100); 
//         }
//         catch (const LibSerial::ReadTimeout&)
//         {
//             RCLCPP_WARN(rclcpp::get_logger("SevenBotSystemHardware"), "Timeout reading from serial port.");
//             return hardware_interface::return_type::OK;
//         }

//         if (buffer.size() == 17 && buffer[0] == 0xFE && buffer[1] == 0xF9)
//         {
//             for (int i = 0; i < 7; ++i)
//             {
//                 uint8_t high_byte = buffer[2 + i * 2];
//                 uint8_t low_byte = buffer[3 + i * 2];

//                 // Parse position
//                 uint16_t raw_position = (static_cast<uint16_t>(high_byte & 0x07) << 7) | (low_byte & 0x7F);
//                 double new_position_deg = sevenbot_format_to_degrees(raw_position);
//                 double new_position_rad = new_position_deg * M_PI / 180.0;

//                 // Simple velocity calculation
//                 if (period.seconds() > 0) {
//                     hw_velocities_[i] = (new_position_rad - hw_positions_[i]) / period.seconds();
//                 }
//                 hw_positions_[i] = new_position_rad;

//                 // Parse force
//                 int force_direction = (high_byte & 0x40) ? -1 : 1;
//                 int force_level = (high_byte >> 3) & 0x07;
//                 hw_forces_[i] = force_direction * force_level;
//             }
//         }
//     }
//     return hardware_interface::return_type::OK;
// }

// hardware_interface::return_type SevenBotSystemHardware::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
// {
//   // The command to set motor positions is 16 bytes long
//   std::vector<uint8_t> command_packet(16);
//   command_packet[0] = 0xFE; // Beginning Flag
//   command_packet[1] = 0xF9; // Instruction Type for setting position

//   for (uint i = 0; i < 7; ++i)
//   {
//       // Convert command from radians to degrees
//       double command_deg = hw_commands_[i] * 180.0 / M_PI;
//       uint16_t position_data = degrees_to_7bot_format(command_deg);

//       // High Byte: 3 high bits of Motor Position
//       command_packet[2 + i * 2] = (position_data >> 7) & 0x07;
//       // Low Byte: 7 low bits of Motor Position
//       command_packet[3 + i * 2] = position_data & 0x7F;
//   }

//   try
//   {
//     serial_port_.Write(command_packet);
//   }
//   catch (const std::exception& e)
//   {
//     RCLCPP_ERROR(rclcpp::get_logger("SevenBotSystemHardware"), "Failed to write to serial port: %s", e.what());
//     return hardware_interface::return_type::ERROR;
//   }

//   return hardware_interface::return_type::OK;
// }

// }  // namespace sevenbot_control

// PLUGINLIB_EXPORT_CLASS(
//   sevenbot_control::SevenBotSystemHardware,
//   hardware_interface::SystemInterface
// )
