// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from champ_msgs:msg/GuardedCommand.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__TRAITS_HPP_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "champ_msgs/msg/detail/guarded_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'velocity'
#include "geometry_msgs/msg/detail/twist__traits.hpp"

namespace champ_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const GuardedCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: operation
  {
    out << "operation: ";
    rosidl_generator_traits::value_to_yaml(msg.operation, out);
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

  // member: issued_ns
  {
    out << "issued_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.issued_ns, out);
    out << ", ";
  }

  // member: start_ns
  {
    out << "start_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.start_ns, out);
    out << ", ";
  }

  // member: deadline_ns
  {
    out << "deadline_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.deadline_ns, out);
    out << ", ";
  }

  // member: velocity
  {
    out << "velocity: ";
    to_flow_style_yaml(msg.velocity, out);
    out << ", ";
  }

  // member: previous_generation
  {
    out << "previous_generation: ";
    rosidl_generator_traits::value_to_yaml(msg.previous_generation, out);
    out << ", ";
  }

  // member: source_stamp_ns
  {
    out << "source_stamp_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.source_stamp_ns, out);
    out << ", ";
  }

  // member: guidance_scope
  {
    out << "guidance_scope: ";
    rosidl_generator_traits::value_to_yaml(msg.guidance_scope, out);
    out << ", ";
  }

  // member: producer_session
  {
    out << "producer_session: ";
    rosidl_generator_traits::value_to_yaml(msg.producer_session, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const GuardedCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: operation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "operation: ";
    rosidl_generator_traits::value_to_yaml(msg.operation, out);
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

  // member: issued_ns
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "issued_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.issued_ns, out);
    out << "\n";
  }

  // member: start_ns
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "start_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.start_ns, out);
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

  // member: velocity
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "velocity:\n";
    to_block_style_yaml(msg.velocity, out, indentation + 2);
  }

  // member: previous_generation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "previous_generation: ";
    rosidl_generator_traits::value_to_yaml(msg.previous_generation, out);
    out << "\n";
  }

  // member: source_stamp_ns
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "source_stamp_ns: ";
    rosidl_generator_traits::value_to_yaml(msg.source_stamp_ns, out);
    out << "\n";
  }

  // member: guidance_scope
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "guidance_scope: ";
    rosidl_generator_traits::value_to_yaml(msg.guidance_scope, out);
    out << "\n";
  }

  // member: producer_session
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "producer_session: ";
    rosidl_generator_traits::value_to_yaml(msg.producer_session, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const GuardedCommand & msg, bool use_flow_style = false)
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
  const champ_msgs::msg::GuardedCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  champ_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use champ_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const champ_msgs::msg::GuardedCommand & msg)
{
  return champ_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<champ_msgs::msg::GuardedCommand>()
{
  return "champ_msgs::msg::GuardedCommand";
}

template<>
inline const char * name<champ_msgs::msg::GuardedCommand>()
{
  return "champ_msgs/msg/GuardedCommand";
}

template<>
struct has_fixed_size<champ_msgs::msg::GuardedCommand>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<champ_msgs::msg::GuardedCommand>
  : std::integral_constant<bool, has_bounded_size<geometry_msgs::msg::Twist>::value> {};

template<>
struct is_message<champ_msgs::msg::GuardedCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__TRAITS_HPP_
