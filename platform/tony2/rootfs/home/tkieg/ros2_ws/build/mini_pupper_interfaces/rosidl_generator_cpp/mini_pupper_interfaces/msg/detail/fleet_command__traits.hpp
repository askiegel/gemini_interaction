// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from mini_pupper_interfaces:msg/FleetCommand.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__TRAITS_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "mini_pupper_interfaces/msg/detail/fleet_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__traits.hpp"

namespace mini_pupper_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const FleetCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: stamp
  {
    out << "stamp: ";
    to_flow_style_yaml(msg.stamp, out);
    out << ", ";
  }

  // member: target_heading
  {
    out << "target_heading: ";
    rosidl_generator_traits::value_to_yaml(msg.target_heading, out);
    out << ", ";
  }

  // member: forward_velocity
  {
    out << "forward_velocity: ";
    rosidl_generator_traits::value_to_yaml(msg.forward_velocity, out);
    out << ", ";
  }

  // member: angular_velocity
  {
    out << "angular_velocity: ";
    rosidl_generator_traits::value_to_yaml(msg.angular_velocity, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const FleetCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: stamp
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stamp:\n";
    to_block_style_yaml(msg.stamp, out, indentation + 2);
  }

  // member: target_heading
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "target_heading: ";
    rosidl_generator_traits::value_to_yaml(msg.target_heading, out);
    out << "\n";
  }

  // member: forward_velocity
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "forward_velocity: ";
    rosidl_generator_traits::value_to_yaml(msg.forward_velocity, out);
    out << "\n";
  }

  // member: angular_velocity
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "angular_velocity: ";
    rosidl_generator_traits::value_to_yaml(msg.angular_velocity, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const FleetCommand & msg, bool use_flow_style = false)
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

}  // namespace mini_pupper_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use mini_pupper_interfaces::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const mini_pupper_interfaces::msg::FleetCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  mini_pupper_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use mini_pupper_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const mini_pupper_interfaces::msg::FleetCommand & msg)
{
  return mini_pupper_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<mini_pupper_interfaces::msg::FleetCommand>()
{
  return "mini_pupper_interfaces::msg::FleetCommand";
}

template<>
inline const char * name<mini_pupper_interfaces::msg::FleetCommand>()
{
  return "mini_pupper_interfaces/msg/FleetCommand";
}

template<>
struct has_fixed_size<mini_pupper_interfaces::msg::FleetCommand>
  : std::integral_constant<bool, has_fixed_size<builtin_interfaces::msg::Time>::value> {};

template<>
struct has_bounded_size<mini_pupper_interfaces::msg::FleetCommand>
  : std::integral_constant<bool, has_bounded_size<builtin_interfaces::msg::Time>::value> {};

template<>
struct is_message<mini_pupper_interfaces::msg::FleetCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__TRAITS_HPP_
