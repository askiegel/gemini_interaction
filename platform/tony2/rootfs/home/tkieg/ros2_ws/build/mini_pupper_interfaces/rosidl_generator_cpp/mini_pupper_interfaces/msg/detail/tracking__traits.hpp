// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from mini_pupper_interfaces:msg/Tracking.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__TRAITS_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "mini_pupper_interfaces/msg/detail/tracking__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace mini_pupper_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const Tracking & msg,
  std::ostream & out)
{
  out << "{";
  // member: confidence
  {
    out << "confidence: ";
    rosidl_generator_traits::value_to_yaml(msg.confidence, out);
    out << ", ";
  }

  // member: center_x
  {
    out << "center_x: ";
    rosidl_generator_traits::value_to_yaml(msg.center_x, out);
    out << ", ";
  }

  // member: top_y
  {
    out << "top_y: ";
    rosidl_generator_traits::value_to_yaml(msg.top_y, out);
    out << ", ";
  }

  // member: bounding_area
  {
    out << "bounding_area: ";
    rosidl_generator_traits::value_to_yaml(msg.bounding_area, out);
    out << ", ";
  }

  // member: track_id
  {
    out << "track_id: ";
    rosidl_generator_traits::value_to_yaml(msg.track_id, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Tracking & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: confidence
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "confidence: ";
    rosidl_generator_traits::value_to_yaml(msg.confidence, out);
    out << "\n";
  }

  // member: center_x
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "center_x: ";
    rosidl_generator_traits::value_to_yaml(msg.center_x, out);
    out << "\n";
  }

  // member: top_y
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "top_y: ";
    rosidl_generator_traits::value_to_yaml(msg.top_y, out);
    out << "\n";
  }

  // member: bounding_area
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "bounding_area: ";
    rosidl_generator_traits::value_to_yaml(msg.bounding_area, out);
    out << "\n";
  }

  // member: track_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "track_id: ";
    rosidl_generator_traits::value_to_yaml(msg.track_id, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Tracking & msg, bool use_flow_style = false)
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
  const mini_pupper_interfaces::msg::Tracking & msg,
  std::ostream & out, size_t indentation = 0)
{
  mini_pupper_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use mini_pupper_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const mini_pupper_interfaces::msg::Tracking & msg)
{
  return mini_pupper_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<mini_pupper_interfaces::msg::Tracking>()
{
  return "mini_pupper_interfaces::msg::Tracking";
}

template<>
inline const char * name<mini_pupper_interfaces::msg::Tracking>()
{
  return "mini_pupper_interfaces/msg/Tracking";
}

template<>
struct has_fixed_size<mini_pupper_interfaces::msg::Tracking>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<mini_pupper_interfaces::msg::Tracking>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<mini_pupper_interfaces::msg::Tracking>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__TRAITS_HPP_
