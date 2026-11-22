// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from mini_pupper_interfaces:msg/FleetCommand.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__BUILDER_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "mini_pupper_interfaces/msg/detail/fleet_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace mini_pupper_interfaces
{

namespace msg
{

namespace builder
{

class Init_FleetCommand_angular_velocity
{
public:
  explicit Init_FleetCommand_angular_velocity(::mini_pupper_interfaces::msg::FleetCommand & msg)
  : msg_(msg)
  {}
  ::mini_pupper_interfaces::msg::FleetCommand angular_velocity(::mini_pupper_interfaces::msg::FleetCommand::_angular_velocity_type arg)
  {
    msg_.angular_velocity = std::move(arg);
    return std::move(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::FleetCommand msg_;
};

class Init_FleetCommand_forward_velocity
{
public:
  explicit Init_FleetCommand_forward_velocity(::mini_pupper_interfaces::msg::FleetCommand & msg)
  : msg_(msg)
  {}
  Init_FleetCommand_angular_velocity forward_velocity(::mini_pupper_interfaces::msg::FleetCommand::_forward_velocity_type arg)
  {
    msg_.forward_velocity = std::move(arg);
    return Init_FleetCommand_angular_velocity(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::FleetCommand msg_;
};

class Init_FleetCommand_target_heading
{
public:
  explicit Init_FleetCommand_target_heading(::mini_pupper_interfaces::msg::FleetCommand & msg)
  : msg_(msg)
  {}
  Init_FleetCommand_forward_velocity target_heading(::mini_pupper_interfaces::msg::FleetCommand::_target_heading_type arg)
  {
    msg_.target_heading = std::move(arg);
    return Init_FleetCommand_forward_velocity(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::FleetCommand msg_;
};

class Init_FleetCommand_stamp
{
public:
  Init_FleetCommand_stamp()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_FleetCommand_target_heading stamp(::mini_pupper_interfaces::msg::FleetCommand::_stamp_type arg)
  {
    msg_.stamp = std::move(arg);
    return Init_FleetCommand_target_heading(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::FleetCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::mini_pupper_interfaces::msg::FleetCommand>()
{
  return mini_pupper_interfaces::msg::builder::Init_FleetCommand_stamp();
}

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__BUILDER_HPP_
