// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from mini_pupper_interfaces:msg/Matrix3x4.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__BUILDER_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "mini_pupper_interfaces/msg/detail/matrix3x4__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace mini_pupper_interfaces
{

namespace msg
{

namespace builder
{

class Init_Matrix3x4_row3
{
public:
  explicit Init_Matrix3x4_row3(::mini_pupper_interfaces::msg::Matrix3x4 & msg)
  : msg_(msg)
  {}
  ::mini_pupper_interfaces::msg::Matrix3x4 row3(::mini_pupper_interfaces::msg::Matrix3x4::_row3_type arg)
  {
    msg_.row3 = std::move(arg);
    return std::move(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Matrix3x4 msg_;
};

class Init_Matrix3x4_row2
{
public:
  explicit Init_Matrix3x4_row2(::mini_pupper_interfaces::msg::Matrix3x4 & msg)
  : msg_(msg)
  {}
  Init_Matrix3x4_row3 row2(::mini_pupper_interfaces::msg::Matrix3x4::_row2_type arg)
  {
    msg_.row2 = std::move(arg);
    return Init_Matrix3x4_row3(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Matrix3x4 msg_;
};

class Init_Matrix3x4_row1
{
public:
  Init_Matrix3x4_row1()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Matrix3x4_row2 row1(::mini_pupper_interfaces::msg::Matrix3x4::_row1_type arg)
  {
    msg_.row1 = std::move(arg);
    return Init_Matrix3x4_row2(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Matrix3x4 msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::mini_pupper_interfaces::msg::Matrix3x4>()
{
  return mini_pupper_interfaces::msg::builder::Init_Matrix3x4_row1();
}

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__BUILDER_HPP_
