// Copyright 2021 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "diffdrive_arduino/diffbot_system.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include <fstream>
#include <iomanip>
#include <string>

namespace diffdrive_arduino {
  namespace {
    bool g_enable_timing_log = true;

    // false = mode lama: read encoder dengan "e", write motor dengan "m"
    // true  = mode transaksi: kirim "x seq left right", terima "fb ..."
    bool g_use_transaction_mode = false;

    std::string g_timing_log_path = "/tmp/satria_timing.csv";
    std::ofstream g_timing_log;

    uint32_t g_seq_id = 0;
    uint32_t g_sent_packets = 0;
    uint32_t g_received_packets = 0;
    uint32_t g_timeout_count = 0;
    uint32_t g_parse_error_count = 0;

    bool g_has_transaction_feedback = false;
    int g_last_left_ticks = 0;
    int g_last_right_ticks = 0;
    int g_last_status_code = -1;

    int64_t now_ns()
    {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      }

    bool param_is_true(const std::string &value)
    {
      return value == "true" || value == "1" || value == "True" || value == "TRUE";
      }

    void open_timing_log()
    {
      if (!g_enable_timing_log || g_timing_log.is_open())
      {
        return;
      }

      g_timing_log.open(g_timing_log_path, std::ios::out);

      g_timing_log
        << "event,seq_id,"
        << "ros_start_ns,ros_write_end_ns,ros_response_ns,"
        << "ros_duration_ms,"
        << "mcu_cmd_rx_us,mcu_motor_update_us,mcu_encoder_read_us,mcu_feedback_tx_us,"
        << "mcu_processing_us,mcu_motor_delay_us,mcu_encoder_delay_us,"
        << "left_cmd,right_cmd,left_ticks,right_ticks,status_code,"
        << "timeout,valid_feedback,sent_packets,received_packets,timeout_count,parse_error_count"
        << std::endl;
      }

    void log_timing_row(
      const std::string &event,
      uint32_t seq_id,
      int64_t ros_start_ns,
      int64_t ros_write_end_ns,
      int64_t ros_response_ns,
      uint32_t mcu_cmd_rx_us,
      uint32_t mcu_motor_update_us,
      uint32_t mcu_encoder_read_us,
      uint32_t mcu_feedback_tx_us,
      int left_cmd,
      int right_cmd,
      int left_ticks,
      int right_ticks,
      int status_code,
      bool timeout,
      bool valid_feedback) {

      if (!g_enable_timing_log) { return;}
      open_timing_log();

      double ros_duration_ms = 0.0;
      if (ros_start_ns > 0 && ros_response_ns > 0) {
        ros_duration_ms = static_cast<double>(ros_response_ns - ros_start_ns) / 1e6;
        }

      uint32_t mcu_processing_us = 0;
      uint32_t mcu_motor_delay_us = 0;
      uint32_t mcu_encoder_delay_us = 0;

      if (mcu_feedback_tx_us >= mcu_cmd_rx_us) {
        mcu_processing_us = mcu_feedback_tx_us - mcu_cmd_rx_us;
        }

      if (mcu_motor_update_us >= mcu_cmd_rx_us) {
        mcu_motor_delay_us = mcu_motor_update_us - mcu_cmd_rx_us;
        }

      if (mcu_encoder_read_us >= mcu_motor_update_us) {
        mcu_encoder_delay_us = mcu_encoder_read_us - mcu_motor_update_us;
        }

      g_timing_log
        << event << ","
        << seq_id << ","
        << ros_start_ns << ","
        << ros_write_end_ns << ","
        << ros_response_ns << ","
        << ros_duration_ms << ","
        << mcu_cmd_rx_us << ","
        << mcu_motor_update_us << ","
        << mcu_encoder_read_us << ","
        << mcu_feedback_tx_us << ","
        << mcu_processing_us << ","
        << mcu_motor_delay_us << ","
        << mcu_encoder_delay_us << ","
        << left_cmd << ","
        << right_cmd << ","
        << left_ticks << ","
        << right_ticks << ","
        << status_code << ","
        << timeout << ","
        << valid_feedback << ","
        << g_sent_packets << ","
        << g_received_packets << ","
        << g_timeout_count << ","
        << g_parse_error_count
        << std::endl;
      }
  }

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }


  cfg_.left_wheel_name = info_.hardware_parameters["left_wheel_name"];
  cfg_.right_wheel_name = info_.hardware_parameters["right_wheel_name"];
  cfg_.loop_rate = std::stof(info_.hardware_parameters["loop_rate"]);
  cfg_.device = info_.hardware_parameters["device"];
  cfg_.baud_rate = std::stoi(info_.hardware_parameters["baud_rate"]);
  cfg_.timeout_ms = std::stoi(info_.hardware_parameters["timeout_ms"]);
  cfg_.enc_counts_per_rev = std::stoi(info_.hardware_parameters["enc_counts_per_rev"]);

  if (info_.hardware_parameters.count("enable_timing_log") > 0) {
    g_enable_timing_log = param_is_true(info_.hardware_parameters["enable_timing_log"]);
    }

  if (info_.hardware_parameters.count("timing_log_path") > 0) {
    g_timing_log_path = info_.hardware_parameters["timing_log_path"];
    }

  if (info_.hardware_parameters.count("transaction_mode") > 0) {
    g_use_transaction_mode = param_is_true(info_.hardware_parameters["transaction_mode"]);
    }

  RCLCPP_INFO(
    rclcpp::get_logger("DiffDriveArduinoHardware"),
    "Timing log: %s, transaction mode: %s, log path: %s",
    g_enable_timing_log ? "enabled" : "disabled",
    g_use_transaction_mode ? "enabled" : "disabled",
    g_timing_log_path.c_str());
  if (info_.hardware_parameters.count("pid_p") > 0) {
    cfg_.pid_p = std::stoi(info_.hardware_parameters["pid_p"]);
    cfg_.pid_d = std::stoi(info_.hardware_parameters["pid_d"]);
    cfg_.pid_i = std::stoi(info_.hardware_parameters["pid_i"]);
    cfg_.pid_o = std::stoi(info_.hardware_parameters["pid_o"]);
    } else {
    RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "PID values not supplied, using defaults.");
  }
  
  wheel_l_.setup(cfg_.left_wheel_name, cfg_.enc_counts_per_rev);
  wheel_r_.setup(cfg_.right_wheel_name, cfg_.enc_counts_per_rev);

  for (const hardware_interface::ComponentInfo & joint : info_.joints) {
    // DiffBotSystem has exactly two states and one command interface on each joint
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveArduinoHardware"),
        "Joint '%s' has %zu command interfaces found. 1 expected.", joint.name.c_str(),
        joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveArduinoHardware"),
        "Joint '%s' have %s command interfaces found. '%s' expected.", joint.name.c_str(),
        joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveArduinoHardware"),
        "Joint '%s' has %zu state interface. 2 expected.", joint.name.c_str(),
        joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveArduinoHardware"),
        "Joint '%s' have '%s' as first state interface. '%s' expected.", joint.name.c_str(),
        joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("DiffDriveArduinoHardware"),
        "Joint '%s' have '%s' as second state interface. '%s' expected.", joint.name.c_str(),
        joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DiffDriveArduinoHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  state_interfaces.emplace_back(hardware_interface::StateInterface(
    wheel_l_.name, hardware_interface::HW_IF_POSITION, &wheel_l_.pos));
  state_interfaces.emplace_back(hardware_interface::StateInterface(
    wheel_l_.name, hardware_interface::HW_IF_VELOCITY, &wheel_l_.vel));

  state_interfaces.emplace_back(hardware_interface::StateInterface(
    wheel_r_.name, hardware_interface::HW_IF_POSITION, &wheel_r_.pos));
  state_interfaces.emplace_back(hardware_interface::StateInterface(
    wheel_r_.name, hardware_interface::HW_IF_VELOCITY, &wheel_r_.vel));

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DiffDriveArduinoHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(hardware_interface::CommandInterface(
    wheel_l_.name, hardware_interface::HW_IF_VELOCITY, &wheel_l_.cmd));

  command_interfaces.emplace_back(hardware_interface::CommandInterface(
    wheel_r_.name, hardware_interface::HW_IF_VELOCITY, &wheel_r_.cmd));

  return command_interfaces;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Configuring ...please wait...");
  if (comms_.connected())
  {
    comms_.disconnect();
  }

  comms_.connect(cfg_.device, cfg_.baud_rate, cfg_.timeout_ms);
  open_timing_log();

  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Successfully configured!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

// hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_cleanup(
//   const rclcpp_lifecycle::State & /*previous_state*/)
// {
//   RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Cleaning up ...please wait...");
//   if (comms_.connected())
//   {
//     comms_.disconnect();
//   }
//   RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Successfully cleaned up!");

//   return hardware_interface::CallbackReturn::SUCCESS;
// }

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Cleaning up ...please wait...");

  if (comms_.connected())
  {
    comms_.stop_motors();
    comms_.disconnect();
  }

  if (g_timing_log.is_open())
  {
    g_timing_log.close();
  }

  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Successfully cleaned up!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Activating ...please wait...");
  if (!comms_.connected())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (cfg_.pid_p > 0)
  {
    comms_.set_pid_values(cfg_.pid_p,cfg_.pid_d,cfg_.pid_i,cfg_.pid_o);
  }
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Successfully activated!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

// hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_deactivate(
//   const rclcpp_lifecycle::State & /*previous_state*/)
// {
//   RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Deactivating ...please wait...");
//   RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Successfully deactivated!");

//   return hardware_interface::CallbackReturn::SUCCESS;
// }

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Deactivating ...please wait...");

  if (comms_.connected())
  {
    comms_.stop_motors();
  }

  RCLCPP_INFO(rclcpp::get_logger("DiffDriveArduinoHardware"), "Successfully deactivated!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

// hardware_interface::return_type DiffDriveArduinoHardware::read(
//   const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
// {
//   if (!comms_.connected())
//   {
//     return hardware_interface::return_type::ERROR;
//   } 

//   auto t_read_start = std::chrono::steady_clock::now();
//   /*only reads encoder data*/
//   comms_.read_encoder_values(wheel_l_.enc, wheel_r_.enc);
//   auto t_feedback_received = std::chrono::steady_clock::now();

//   double delta_seconds = period.seconds();

//   double pos_prev = wheel_l_.pos;
//   wheel_l_.pos = wheel_l_.calc_enc_angle();
//   wheel_l_.vel = (wheel_l_.pos - pos_prev) / delta_seconds;

//   pos_prev = wheel_r_.pos;
//   wheel_r_.pos = wheel_r_.calc_enc_angle();
//   wheel_r_.vel = (wheel_r_.pos - pos_prev) / delta_seconds;

//   return hardware_interface::return_type::OK;
// }
hardware_interface::return_type DiffDriveArduinoHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!comms_.connected())
  {
    return hardware_interface::return_type::ERROR;
  }

  int left_enc = wheel_l_.enc;
  int right_enc = wheel_r_.enc;

  if (g_use_transaction_mode)
  {
    // In transaction mode, encoder feedback is received during write()
    // and consumed here in the next read cycle.
    if (g_has_transaction_feedback)
    {
      left_enc = g_last_left_ticks;
      right_enc = g_last_right_ticks;

      wheel_l_.enc = left_enc;
      wheel_r_.enc = right_enc;

      g_has_transaction_feedback = false;
    }
  }
  else
  {
    // Legacy mode: request encoder using "e".
    ArduinoComms::RosSerialTiming read_timing;

    bool ok = comms_.read_encoder_values_timed(left_enc, right_enc, read_timing);

    if (!ok)
    {
      if (read_timing.timeout)
      {
        g_timeout_count++;
      }
      else
      {
        g_parse_error_count++;
      }

      log_timing_row(
        "legacy_read_encoder",
        g_seq_id,
        read_timing.write_start_ns,
        read_timing.write_end_ns,
        read_timing.response_received_ns,
        0, 0, 0, 0,
        0, 0,
        wheel_l_.enc,
        wheel_r_.enc,
        -1,
        read_timing.timeout,
        false);

      return hardware_interface::return_type::OK;
    }

    g_received_packets++;

    wheel_l_.enc = left_enc;
    wheel_r_.enc = right_enc;

    log_timing_row(
      "legacy_read_encoder",
      g_seq_id,
      read_timing.write_start_ns,
      read_timing.write_end_ns,
      read_timing.response_received_ns,
      0, 0, 0, 0,
      0, 0,
      wheel_l_.enc,
      wheel_r_.enc,
      0,
      false,
      true);
  }

  double delta_seconds = period.seconds();
  if (delta_seconds <= 0.0)
  {
    return hardware_interface::return_type::OK;
  }

  double pos_prev = wheel_l_.pos;
  wheel_l_.pos = wheel_l_.calc_enc_angle();
  wheel_l_.vel = (wheel_l_.pos - pos_prev) / delta_seconds;

  pos_prev = wheel_r_.pos;
  wheel_r_.pos = wheel_r_.calc_enc_angle();
  wheel_r_.vel = (wheel_r_.pos - pos_prev) / delta_seconds;

  return hardware_interface::return_type::OK;
}

// hardware_interface::return_type diffdrive_arduino::DiffDriveArduinoHardware::write(
//   const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
// {
//   if (!comms_.connected())
//   {
//     return hardware_interface::return_type::ERROR;
//   }

//   int motor_l_counts_per_loop = wheel_l_.cmd / wheel_l_.rads_per_count / cfg_.loop_rate;
//   int motor_r_counts_per_loop = wheel_r_.cmd / wheel_r_.rads_per_count / cfg_.loop_rate;
  
//   auto t_write_start = std::chrono::steady_clock::now();
//   comms_.set_motor_values(motor_l_counts_per_loop, motor_r_counts_per_loop);
//   auto t_write_end = std::chrono::steady_clock::now();
  
//   return hardware_interface::return_type::OK;
// }

  hardware_interface::return_type DiffDriveArduinoHardware::write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    if (!comms_.connected())
    {
      return hardware_interface::return_type::ERROR;
    }

    int motor_l_counts_per_loop = wheel_l_.cmd / wheel_l_.rads_per_count / cfg_.loop_rate;
    int motor_r_counts_per_loop = wheel_r_.cmd / wheel_r_.rads_per_count / cfg_.loop_rate;

    uint32_t seq = ++g_seq_id;
    g_sent_packets++;

    if (g_use_transaction_mode)
    {
      auto result = comms_.command_feedback_transaction(
        seq,
        motor_l_counts_per_loop,
        motor_r_counts_per_loop);

      if (result.ros_timing.timeout)
      {
        g_timeout_count++;
      }

      if (result.feedback.valid && result.feedback.seq_id == seq)
      {
        g_received_packets++;

        g_last_left_ticks = result.feedback.left_ticks;
        g_last_right_ticks = result.feedback.right_ticks;
        g_last_status_code = result.feedback.status_code;
        g_has_transaction_feedback = true;

        log_timing_row(
          "transaction_write_feedback",
          seq,
          result.ros_timing.write_start_ns,
          result.ros_timing.write_end_ns,
          result.ros_timing.response_received_ns,
          result.feedback.cmd_rx_us,
          result.feedback.motor_update_us,
          result.feedback.encoder_read_us,
          result.feedback.feedback_tx_us,
          motor_l_counts_per_loop,
          motor_r_counts_per_loop,
          result.feedback.left_ticks,
          result.feedback.right_ticks,
          result.feedback.status_code,
          result.ros_timing.timeout,
          true);
      }
      else
      {
        g_parse_error_count++;

        log_timing_row(
          "transaction_write_feedback",
          seq,
          result.ros_timing.write_start_ns,
          result.ros_timing.write_end_ns,
          result.ros_timing.response_received_ns,
          0, 0, 0, 0,
          motor_l_counts_per_loop,
          motor_r_counts_per_loop,
          wheel_l_.enc,
          wheel_r_.enc,
          -1,
          result.ros_timing.timeout,
          false);
      }
    }
    else
    {
      ArduinoComms::RosSerialTiming write_timing;

      bool ok = comms_.set_motor_values_timed(
        motor_l_counts_per_loop,
        motor_r_counts_per_loop,
        write_timing);

      if (!ok || write_timing.timeout)
      {
        g_timeout_count++;
      }
      else
      {
        g_received_packets++;
      }

      log_timing_row(
        "legacy_write_motor",
        seq,
        write_timing.write_start_ns,
        write_timing.write_end_ns,
        write_timing.response_received_ns,
        0, 0, 0, 0,
        motor_l_counts_per_loop,
        motor_r_counts_per_loop,
        wheel_l_.enc,
        wheel_r_.enc,
        ok ? 0 : -1,
        write_timing.timeout,
        ok);
    }

    return hardware_interface::return_type::OK;
  }

}  // namespace diffdrive_arduino



#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  diffdrive_arduino::DiffDriveArduinoHardware, hardware_interface::SystemInterface)
