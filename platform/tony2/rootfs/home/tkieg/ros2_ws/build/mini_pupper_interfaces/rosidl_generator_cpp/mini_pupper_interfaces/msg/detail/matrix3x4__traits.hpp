// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from mini_pupper_interfaces:msg/Matrix3x4.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__TRAITS_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "mini_pupper_interfaces/msg/detail/matrix3x4__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace mini_pupper_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const Matrix3x4 & msg,
  std::ostream & out)
{
  out << "{";
  // member: row1
  {
    if (msg.row1.size() == 0) {
      out << "row1: []";
    } else {
      out << "row1: [";
      size_t pending_items = msg.row1.size();
      for (auto item : msg.row1) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: row2
  {
    if (msg.row2.size() == 0) {
      out << "row2: []";
    } else {
      out << "row2: [";
      size_t pending_items = msg.row2.size();
      for (auto item : msg.row2) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: row3
  {
    if (msg.row3.size() == 0) {
      out << "row3: []";
    } else {
      out << "row3: [";
      size_t pending_items = msg.row3.size();
      for (auto item : msg.row3) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const Matrix3x4 & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: row1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.row1.size() == 0) {
      out << "row1: []\n";
    } else {
      out << "row1:\n";
      for (auto item : msg.row1) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: row2
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.row2.size() == 0) {
      out << "row2: []\n";
    } else {
      out << "row2:\n";
      for (auto item : msg.row2) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: row3
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.row3.size() == 0) {
      out << "row3: []\n";
    } else {
      out << "row3:\n";
      for (auto item : msg.row3) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Matrix3x4 & msg, bool use_flow_style = false)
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
  const mini_pupper_interfaces::msg::Matrix3x4 & msg,
  std::ostream & out, size_t indentation = 0)
{
  mini_pupper_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use mini_pupper_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const mini_pupper_interfaces::msg::Matrix3x4 & msg)
{
  return mini_pupper_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<mini_pupper_interfaces::msg::Matrix3x4>()
{
  return "mini_pupper_interfaces::msg::Matrix3x4";
}

template<>
inline const char * name<mini_pupper_interfaces::msg::Matrix3x4>()
{
  return "mini_pupper_interfaces/msg/Matrix3x4";
}

template<>
struct has_fixed_size<mini_pupper_interfaces::msg::Matrix3x4>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<mini_pupper_interfaces::msg::Matrix3x4>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<mini_pupper_interfaces::msg::Matrix3x4>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__TRAITS_HPP_
