// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from mini_pupper_interfaces:msg/Command.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__TRAITS_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "mini_pupper_interfaces/msg/detail/command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'legs_location'
#include "mini_pupper_interfaces/msg/detail/matrix3x4__traits.hpp"

namespace mini_pupper_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const Command & msg,
  std::ostream & out)
{
  out << "{";
  // member: horizontal_velocity
  {
    if (msg.horizontal_velocity.size() == 0) {
      out << "horizontal_velocity: []";
    } else {
      out << "horizontal_velocity: [";
      size_t pending_items = msg.horizontal_velocity.size();
      for (auto item : msg.horizontal_velocity) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: yaw_rate
  {
    out << "yaw_rate: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_rate, out);
    out << ", ";
  }

  // member: height
  {
    out << "height: ";
    rosidl_generator_traits::value_to_yaml(msg.height, out);
    out << ", ";
  }

  // member: pitch
  {
    out << "pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.pitch, out);
    out << ", ";
  }

  // member: roll
  {
    out << "roll: ";
    rosidl_generator_traits::value_to_yaml(msg.roll, out);
    out << ", ";
  }

  // member: yaw
  {
    out << "yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw, out);
    out << ", ";
  }

  // member: activation
  {
    out << "activation: ";
    rosidl_generator_traits::value_to_yaml(msg.activation, out);
    out << ", ";
  }

  // member: legs_location
  {
    out << "legs_location: ";
    to_flow_style_yaml(msg.legs_location, out);
    out << ", ";
  }

  // member: hop_event
  {
    out << "hop_event: ";
    rosidl_generator_traits::value_to_yaml(msg.hop_event, out);
    out << ", ";
  }

  // member: trot_event
  {
    out << "trot_event: ";
    rosidl_generator_traits::value_to_yaml(msg.trot_event, out);
    out << ", ";
  }

  // member: activate_event
  {
    out << "activate_event: ";
    rosidl_generator_traits::value_to_yaml(msg.activate_event, out);
    out << ", ";
  }

  // member: dance_activate_event
  {
    out << "dance_activate_event: ";
    rosidl_generator_traits::value_to_yaml(msg.dance_activate_event, out);
    out << ", ";
  }

  // member: pseudo_dance_event
  {
    out << "pseudo_dance_event: ";
    rosidl_generator_traits::value_to_yaml(msg.pseudo_dance_event, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Command & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: horizontal_velocity
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.horizontal_velocity.size() == 0) {
      out << "horizontal_velocity: []\n";
    } else {
      out << "horizontal_velocity:\n";
      for (auto item : msg.horizontal_velocity) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: yaw_rate
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "yaw_rate: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_rate, out);
    out << "\n";
  }

  // member: height
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "height: ";
    rosidl_generator_traits::value_to_yaml(msg.height, out);
    out << "\n";
  }

  // member: pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.pitch, out);
    out << "\n";
  }

  // member: roll
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "roll: ";
    rosidl_generator_traits::value_to_yaml(msg.roll, out);
    out << "\n";
  }

  // member: yaw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw, out);
    out << "\n";
  }

  // member: activation
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "activation: ";
    rosidl_generator_traits::value_to_yaml(msg.activation, out);
    out << "\n";
  }

  // member: legs_location
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "legs_location:\n";
    to_block_style_yaml(msg.legs_location, out, indentation + 2);
  }

  // member: hop_event
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "hop_event: ";
    rosidl_generator_traits::value_to_yaml(msg.hop_event, out);
    out << "\n";
  }

  // member: trot_event
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "trot_event: ";
    rosidl_generator_traits::value_to_yaml(msg.trot_event, out);
    out << "\n";
  }

  // member: activate_event
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "activate_event: ";
    rosidl_generator_traits::value_to_yaml(msg.activate_event, out);
    out << "\n";
  }

  // member: dance_activate_event
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "dance_activate_event: ";
    rosidl_generator_traits::value_to_yaml(msg.dance_activate_event, out);
    out << "\n";
  }

  // member: pseudo_dance_event
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pseudo_dance_event: ";
    rosidl_generator_traits::value_to_yaml(msg.pseudo_dance_event, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Command & msg, bool use_flow_style = false)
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
  const mini_pupper_interfaces::msg::Command & msg,
  std::ostream & out, size_t indentation = 0)
{
  mini_pupper_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use mini_pupper_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const mini_pupper_interfaces::msg::Command & msg)
{
  return mini_pupper_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<mini_pupper_interfaces::msg::Command>()
{
  return "mini_pupper_interfaces::msg::Command";
}

template<>
inline const char * name<mini_pupper_interfaces::msg::Command>()
{
  return "mini_pupper_interfaces/msg/Command";
}

template<>
struct has_fixed_size<mini_pupper_interfaces::msg::Command>
  : std::integral_constant<bool, has_fixed_size<mini_pupper_interfaces::msg::Matrix3x4>::value> {};

template<>
struct has_bounded_size<mini_pupper_interfaces::msg::Command>
  : std::integral_constant<bool, has_bounded_size<mini_pupper_interfaces::msg::Matrix3x4>::value> {};

template<>
struct is_message<mini_pupper_interfaces::msg::Command>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__TRAITS_HPP_
