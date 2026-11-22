// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from champ_msgs:msg/GuardedCommandStatus.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__TRAITS_HPP_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "champ_msgs/msg/detail/guarded_command_status__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'velocity'
#include "geometry_msgs/msg/detail/twist__traits.hpp"

namespace champ_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const GuardedCommandStatus & msg,
  std::ostream & out)
{
  out << "{";
  // member: protocol_version
  {
    out << "protocol_version: ";
    rosidl_generator_traits::value_to_yaml(msg.protocol_version, out);
    out << ", ";
  }

  // member: controller_session
  {
    out << "controller_session: ";
    rosidl_generator_traits::value_to_yaml(msg.controller_session, out);
    out << ", ";
  }

  // member: host_boot_id
  {
    out << "host_boot_id: ";
    rosidl_generator_traits::value_to_yaml(msg.host_boot_id, out);
    out << ", ";
  }

  // member: bridge_epoch
  {
    out << "bridge_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.bridge_epoch, out);
    out << ", ";
  }

  // member: evaluated_ns
  {
    out << "evaluated_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.evaluated_ns, out);
    out << ", ";
  }

  // member: generation
  {
    out << "generation: ";
    rosidl_generator_traits::value_to_yaml(msg.generation, out);
    out << ", ";
  }

  // member: sequence
  {
    out << "sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.sequence, out);
    out << ", ";
  }

  // member: synchronized
  {
    out << "synchronized: ";
    rosidl_generator_traits::value_to_yaml(msg.synchronized, out);
    out << ", ";
  }

  // member: active
  {
    out << "active: ";
    rosidl_generator_traits::value_to_yaml(msg.active, out);
    out << ", ";
  }

  // member: gait_zero
  {
    out << "gait_zero: ";
    rosidl_generator_traits::value_to_yaml(msg.gait_zero, out);
    out << ", ";
  }

  // member: deadline_ns
  {
    out << "deadline_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.deadline_ns, out);
    out << ", ";
  }

  // member: reason
  {
    out << "reason: ";
    rosidl_generator_traits::value_to_yaml(msg.reason, out);
    out << ", ";
  }

  // member: last_operation
  {
    out << "last_operation: ";
    rosidl_generator_traits::value_to_yaml(msg.last_operation, out);
    out << ", ";
  }

  // member: last_request_generation
  {
    out << "last_request_generation: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_generation, out);
    out << ", ";
  }

  // member: last_request_sequence
  {
    out << "last_request_sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_sequence, out);
    out << ", ";
  }

  // member: last_request_issued_ns
  {
    out << "last_request_issued_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_issued_ns, out);
    out << ", ";
  }

  // member: last_request_accepted
  {
    out << "last_request_accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_accepted, out);
    out << ", ";
  }

  // member: velocity
  {
    out << "velocity: ";
    to_flow_style_yaml(msg.velocity, out);
    out << ", ";
  }

  // member: guided_handoff_supported
  {
    out << "guided_handoff_supported: ";
    rosidl_generator_traits::value_to_yaml(msg.guided_handoff_supported, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const GuardedCommandStatus & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: protocol_version
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "protocol_version: ";
    rosidl_generator_traits::value_to_yaml(msg.protocol_version, out);
    out << "\n";
  }

  // member: controller_session
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "controller_session: ";
    rosidl_generator_traits::value_to_yaml(msg.controller_session, out);
    out << "\n";
  }

  // member: host_boot_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "host_boot_id: ";
    rosidl_generator_traits::value_to_yaml(msg.host_boot_id, out);
    out << "\n";
  }

  // member: bridge_epoch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "bridge_epoch: ";
    rosidl_generator_traits::value_to_yaml(msg.bridge_epoch, out);
    out << "\n";
  }

  // member: evaluated_ns
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "evaluated_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.evaluated_ns, out);
    out << "\n";
  }

  // member: generation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "generation: ";
    rosidl_generator_traits::value_to_yaml(msg.generation, out);
    out << "\n";
  }

  // member: sequence
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.sequence, out);
    out << "\n";
  }

  // member: synchronized
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "synchronized: ";
    rosidl_generator_traits::value_to_yaml(msg.synchronized, out);
    out << "\n";
  }

  // member: active
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "active: ";
    rosidl_generator_traits::value_to_yaml(msg.active, out);
    out << "\n";
  }

  // member: gait_zero
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "gait_zero: ";
    rosidl_generator_traits::value_to_yaml(msg.gait_zero, out);
    out << "\n";
  }

  // member: deadline_ns
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "deadline_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.deadline_ns, out);
    out << "\n";
  }

  // member: reason
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "reason: ";
    rosidl_generator_traits::value_to_yaml(msg.reason, out);
    out << "\n";
  }

  // member: last_operation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_operation: ";
    rosidl_generator_traits::value_to_yaml(msg.last_operation, out);
    out << "\n";
  }

  // member: last_request_generation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_request_generation: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_generation, out);
    out << "\n";
  }

  // member: last_request_sequence
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_request_sequence: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_sequence, out);
    out << "\n";
  }

  // member: last_request_issued_ns
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_request_issued_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_issued_ns, out);
    out << "\n";
  }

  // member: last_request_accepted
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_request_accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.last_request_accepted, out);
    out << "\n";
  }

  // member: velocity
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "velocity:\n";
    to_block_style_yaml(msg.velocity, out, indentation + 2);
  }

  // member: guided_handoff_supported
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "guided_handoff_supported: ";
    rosidl_generator_traits::value_to_yaml(msg.guided_handoff_supported, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const GuardedCommandStatus & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace champ_msgs

namespace rosidl_generator_traits
{

[[deprecated("use champ_msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const champ_msgs::msg::GuardedCommandStatus & msg,
  std::ostream & out, size_t indentation = 0)
{
  champ_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use champ_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const champ_msgs::msg::GuardedCommandStatus & msg)
{
  return champ_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<champ_msgs::msg::GuardedCommandStatus>()
{
  return "champ_msgs::msg::GuardedCommandStatus";
}

template<>
inline const char * name<champ_msgs::msg::GuardedCommandStatus>()
{
  return "champ_msgs/msg/GuardedCommandStatus";
}

template<>
struct has_fixed_size<champ_msgs::msg::GuardedCommandStatus>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<champ_msgs::msg::GuardedCommandStatus>
  : std::integral_constant<bool, has_bounded_size<geometry_msgs::msg::Twist>::value> {};

template<>
struct is_message<champ_msgs::msg::GuardedCommandStatus>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__TRAITS_HPP_
