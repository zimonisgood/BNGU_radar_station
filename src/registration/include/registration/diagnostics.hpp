// Small diagnostic_msgs helpers for the registration nodes.
#pragma once

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

#include <iomanip>
#include <map>
#include <sstream>
#include <string>

namespace registration {

inline std::string formatStamp(const builtin_interfaces::msg::Time & stamp)
{
  std::ostringstream text;
  text << stamp.sec << "." << std::setw(9) << std::setfill('0') << stamp.nanosec;
  return text.str();
}

inline std::string formatDouble(double value, int precision = 6)
{
  std::ostringstream text;
  text.setf(std::ios::fixed);
  text.precision(precision);
  text << value;
  return text.str();
}

inline diagnostic_msgs::msg::DiagnosticStatus makeDiagnosticStatus(
  const std::string & name, const std::string & hardware_id, std::uint8_t level,
  const std::string & message,
  const std::map<std::string, std::string> & values)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = level;
  status.name = name;
  status.message = message;
  status.hardware_id = hardware_id;
  for (const auto & entry : values) {
    diagnostic_msgs::msg::KeyValue value;
    value.key = entry.first;
    value.value = entry.second;
    status.values.push_back(value);
  }
  return status;
}

}  // namespace registration
