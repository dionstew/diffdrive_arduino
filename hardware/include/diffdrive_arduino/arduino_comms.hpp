// #ifndef DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP
// #define DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP

// // #include <cstring>
// #include <sstream>
// // #include <cstdlib>
// #include <libserial/SerialPort.h>
// #include <iostream>


// LibSerial::BaudRate convert_baud_rate(int baud_rate)
// {
//   // Just handle some common baud rates
//   switch (baud_rate)
//   {
//     case 1200: return LibSerial::BaudRate::BAUD_1200;
//     case 1800: return LibSerial::BaudRate::BAUD_1800;
//     case 2400: return LibSerial::BaudRate::BAUD_2400;
//     case 4800: return LibSerial::BaudRate::BAUD_4800;
//     case 9600: return LibSerial::BaudRate::BAUD_9600;
//     case 19200: return LibSerial::BaudRate::BAUD_19200;
//     case 38400: return LibSerial::BaudRate::BAUD_38400;
//     case 57600: return LibSerial::BaudRate::BAUD_57600;
//     case 115200: return LibSerial::BaudRate::BAUD_115200;
//     case 230400: return LibSerial::BaudRate::BAUD_230400;
//     default:
//       std::cout << "Error! Baud rate " << baud_rate << " not supported! Default to 57600" << std::endl;
//       return LibSerial::BaudRate::BAUD_57600;
//   }
// }

// class ArduinoComms
// {

// public:

//   ArduinoComms() = default;

//   void connect(const std::string &serial_device, int32_t baud_rate, int32_t timeout_ms)
//   {  
//     timeout_ms_ = timeout_ms;
//     serial_conn_.Open(serial_device);
//     serial_conn_.SetBaudRate(convert_baud_rate(baud_rate));
    
//     // Flush only once during connection.
//     // Do not flush every transaction because it can discard unread feedback.
//     serial_conn_.FlushIOBuffers();
//   }

//   void disconnect()
//   {
//     serial_conn_.Close();
//   }

//   bool connected() const
//   {
//     return serial_conn_.IsOpen();
//   }


//   std::string send_msg(const std::string &msg_to_send, bool print_output = false)
//   {
//     serial_conn_.Write(msg_to_send);

//     std::string response = "";
//     try
//     {
//       // Responses end with \r\n so we will read up to (and including) the \n.
//       serial_conn_.ReadLine(response, '\n', timeout_ms_);
//     }
//     catch (const LibSerial::ReadTimeout&)
//     {
//         std::cerr << "The ReadByte() call has timed out." << std::endl ;
//     }

//     if (print_output)
//     {
//       std::cout << "Sent: " << msg_to_send << " Recv: " << response << std::endl;
//     }

//     return response;
//   }

//   void send_empty_msg()
//   {
//     std::string response = send_msg("\r");
//   }

//   void read_encoder_values(int &val_1, int &val_2)
//   {
//     std::string response = send_msg("e\r");

//     std::string delimiter = " ";
//     size_t del_pos = response.find(delimiter);
//     std::string token_1 = response.substr(0, del_pos);
//     std::string token_2 = response.substr(del_pos + delimiter.length());

//     val_1 = std::atoi(token_1.c_str());
//     val_2 = std::atoi(token_2.c_str());
//   }

//   void set_motor_values(int val_1, int val_2)
//   {
//     std::stringstream ss;
//     ss << "m " << val_1 << " " << val_2 << "\r";
//     send_msg(ss.str());
//   }

//   void set_pid_values(int k_p, int k_d, int k_i, int k_o)
//   {
//     std::stringstream ss;
//     ss << "u " << k_p << ":" << k_d << ":" << k_i << ":" << k_o << "\r";
//     send_msg(ss.str());
//   }

// private:
//     LibSerial::SerialPort serial_conn_;
//     int timeout_ms_;
// };

// #endif // DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP

#ifndef DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP
#define DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <libserial/SerialPort.h>

LibSerial::BaudRate convert_baud_rate(int baud_rate)
{
  switch (baud_rate)
  {
    case 1200: return LibSerial::BaudRate::BAUD_1200;
    case 1800: return LibSerial::BaudRate::BAUD_1800;
    case 2400: return LibSerial::BaudRate::BAUD_2400;
    case 4800: return LibSerial::BaudRate::BAUD_4800;
    case 9600: return LibSerial::BaudRate::BAUD_9600;
    case 19200: return LibSerial::BaudRate::BAUD_19200;
    case 38400: return LibSerial::BaudRate::BAUD_38400;
    case 57600: return LibSerial::BaudRate::BAUD_57600;
    case 115200: return LibSerial::BaudRate::BAUD_115200;
    case 230400: return LibSerial::BaudRate::BAUD_230400;
    default:
      std::cout << "Error! Baud rate " << baud_rate
                << " not supported! Default to 57600" << std::endl;
      return LibSerial::BaudRate::BAUD_57600;
  }
}

class ArduinoComms
{
public:
  struct RosSerialTiming
  {
    int64_t write_start_ns = 0;
    int64_t write_end_ns = 0;
    int64_t response_received_ns = 0;
    bool timeout = false;
    bool valid_response = false;
    std::string raw_response;
  };

  struct McuFeedback
  {
    bool valid = false;

    uint32_t seq_id = 0;

    uint32_t cmd_rx_us = 0;
    uint32_t motor_update_us = 0;
    uint32_t encoder_read_us = 0;
    uint32_t feedback_tx_us = 0;

    int left_ticks = 0;
    int right_ticks = 0;

    int status_code = -1;
  };

  struct TransactionResult
  {
    RosSerialTiming ros_timing;
    McuFeedback feedback;
  };

  ArduinoComms() = default;

  void connect(const std::string &serial_device, int32_t baud_rate, int32_t timeout_ms)
  {
    timeout_ms_ = timeout_ms;

    serial_conn_.Open(serial_device);
    serial_conn_.SetBaudRate(convert_baud_rate(baud_rate));

    // Flush only once during connection.
    // Do not flush every transaction because it can discard unread feedback.
    serial_conn_.FlushIOBuffers();
  }

  void disconnect()
  {
    if (serial_conn_.IsOpen())
    {
      serial_conn_.Close();
    }
  }

  bool connected() const
  {
    return serial_conn_.IsOpen();
  }

  static int64_t now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  static std::vector<std::string> split_tokens(const std::string &input)
  {
    std::stringstream ss(input);
    std::string token;
    std::vector<std::string> tokens;

    while (ss >> token)
    {
      tokens.push_back(token);
    }

    return tokens;
  }

  RosSerialTiming send_msg_timed(
    const std::string &msg_to_send,
    bool expect_response = true,
    bool print_output = false)
  {
    RosSerialTiming timing;

    timing.write_start_ns = now_ns();
    serial_conn_.Write(msg_to_send);
    timing.write_end_ns = now_ns();

    if (expect_response)
    {
      try
      {
        std::string response;
        serial_conn_.ReadLine(response, '\n', timeout_ms_);

        timing.response_received_ns = now_ns();
        timing.raw_response = response;
        timing.valid_response = !response.empty();
      }
      catch (const LibSerial::ReadTimeout &)
      {
        timing.response_received_ns = now_ns();
        timing.timeout = true;
        timing.valid_response = false;
        timing.raw_response = "";
      }
    }

    if (print_output)
    {
      std::cout << "Sent: " << msg_to_send
                << " Recv: " << timing.raw_response
                << " Timeout: " << timing.timeout
                << std::endl;
    }

    return timing;
  }

  std::string send_msg(const std::string &msg_to_send, bool print_output = false)
  {
    auto timing = send_msg_timed(msg_to_send, true, print_output);
    return timing.raw_response;
  }

  void send_empty_msg()
  {
    send_msg("\r");
  }

  bool parse_legacy_encoder_response(
    const std::string &response,
    int &val_1,
    int &val_2)
  {
    auto tokens = split_tokens(response);

    if (tokens.size() < 2)
    {
      return false;
    }

    val_1 = std::atoi(tokens[0].c_str());
    val_2 = std::atoi(tokens[1].c_str());

    return true;
  }

  bool read_encoder_values(int &val_1, int &val_2)
  {
    auto timing = send_msg_timed("e\r", true, false);

    if (timing.timeout || !timing.valid_response)
    {
      return false;
    }

    return parse_legacy_encoder_response(timing.raw_response, val_1, val_2);
  }

  bool read_encoder_values_timed(
    int &val_1,
    int &val_2,
    RosSerialTiming &timing)
  {
    timing = send_msg_timed("e\r", true, false);

    if (timing.timeout || !timing.valid_response)
    {
      return false;
    }

    return parse_legacy_encoder_response(timing.raw_response, val_1, val_2);
  }

  bool set_motor_values(int val_1, int val_2)
  {
    std::stringstream ss;
    ss << "m " << val_1 << " " << val_2 << "\r";

    auto timing = send_msg_timed(ss.str(), true, false);
    return !timing.timeout;
  }

  bool set_motor_values_timed(
    int val_1,
    int val_2,
    RosSerialTiming &timing)
  {
    std::stringstream ss;
    ss << "m " << val_1 << " " << val_2 << "\r";

    timing = send_msg_timed(ss.str(), true, false);
    return !timing.timeout;
  }

  bool set_motor_values_with_seq_timed(
    uint32_t seq_id,
    int val_1,
    int val_2,
    RosSerialTiming &timing)
  {
    std::stringstream ss;
    ss << "m " << seq_id << " " << val_1 << " " << val_2 << "\r";

    timing = send_msg_timed(ss.str(), true, false);
    return !timing.timeout;
  }

  bool stop_motors()
  {
    RosSerialTiming timing;
    return set_motor_values_timed(0, 0, timing);
  }

  bool parse_transaction_feedback(
    const std::string &response,
    McuFeedback &feedback)
  {
    auto tokens = split_tokens(response);

    // Expected:
    // fb seq cmd_rx_us motor_update_us encoder_read_us feedback_tx_us left_ticks right_ticks status_code
    if (tokens.size() < 9)
    {
      return false;
    }

    if (tokens[0] != "fb")
    {
      return false;
    }

    feedback.seq_id = static_cast<uint32_t>(std::stoul(tokens[1]));
    feedback.cmd_rx_us = static_cast<uint32_t>(std::stoul(tokens[2]));
    feedback.motor_update_us = static_cast<uint32_t>(std::stoul(tokens[3]));
    feedback.encoder_read_us = static_cast<uint32_t>(std::stoul(tokens[4]));
    feedback.feedback_tx_us = static_cast<uint32_t>(std::stoul(tokens[5]));
    feedback.left_ticks = std::atoi(tokens[6].c_str());
    feedback.right_ticks = std::atoi(tokens[7].c_str());
    feedback.status_code = std::atoi(tokens[8].c_str());

    feedback.valid = true;
    return true;
  }

  TransactionResult command_feedback_transaction(
    uint32_t seq_id,
    int left_cmd,
    int right_cmd)
  {
    TransactionResult result;

    std::stringstream ss;
    ss << "x " << seq_id << " " << left_cmd << " " << right_cmd << "\r";

    result.ros_timing = send_msg_timed(ss.str(), true, false);

    if (!result.ros_timing.timeout && result.ros_timing.valid_response)
    {
      try
      {
        result.feedback.valid =
          parse_transaction_feedback(result.ros_timing.raw_response, result.feedback);
      }
      catch (...)
      {
        result.feedback.valid = false;
      }
    }

    return result;
  }

  void set_pid_values(int k_p, int k_d, int k_i, int k_o)
  {
    std::stringstream ss;
    ss << "u " << k_p << ":" << k_d << ":" << k_i << ":" << k_o << "\r";
    send_msg(ss.str());
  }

private:
  LibSerial::SerialPort serial_conn_;
  int timeout_ms_ = 50;
};

#endif // DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP