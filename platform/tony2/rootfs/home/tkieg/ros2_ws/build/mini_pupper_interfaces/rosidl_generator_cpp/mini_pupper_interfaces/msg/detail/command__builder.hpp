// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from mini_pupper_interfaces:msg/Command.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__BUILDER_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "mini_pupper_interfaces/msg/detail/command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace mini_pupper_interfaces
{

namespace msg
{

namespace builder
{

class Init_Command_pseudo_dance_event
{
public:
  explicit Init_Command_pseudo_dance_event(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  ::mini_pupper_interfaces::msg::Command pseudo_dance_event(::mini_pupper_interfaces::msg::Command::_pseudo_dance_event_type arg)
  {
    msg_.pseudo_dance_event = std::move(arg);
    return std::move(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_dance_activate_event
{
public:
  explicit Init_Command_dance_activate_event(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_pseudo_dance_event dance_activate_event(::mini_pupper_interfaces::msg::Command::_dance_activate_event_type arg)
  {
    msg_.dance_activate_event = std::move(arg);
    return Init_Command_pseudo_dance_event(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_activate_event
{
public:
  explicit Init_Command_activate_event(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_dance_activate_event activate_event(::mini_pupper_interfaces::msg::Command::_activate_event_type arg)
  {
    msg_.activate_event = std::move(arg);
    return Init_Command_dance_activate_event(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_trot_event
{
public:
  explicit Init_Command_trot_event(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_activate_event trot_event(::mini_pupper_interfaces::msg::Command::_trot_event_type arg)
  {
    msg_.trot_event = std::move(arg);
    return Init_Command_activate_event(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_hop_event
{
public:
  explicit Init_Command_hop_event(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_trot_event hop_event(::mini_pupper_interfaces::msg::Command::_hop_event_type arg)
  {
    msg_.hop_event = std::move(arg);
    return Init_Command_trot_event(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_legs_location
{
public:
  explicit Init_Command_legs_location(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_hop_event legs_location(::mini_pupper_interfaces::msg::Command::_legs_location_type arg)
  {
    msg_.legs_location = std::move(arg);
    return Init_Command_hop_event(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_activation
{
public:
  explicit Init_Command_activation(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_legs_location activation(::mini_pupper_interfaces::msg::Command::_activation_type arg)
  {
    msg_.activation = std::move(arg);
    return Init_Command_legs_location(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_yaw
{
public:
  explicit Init_Command_yaw(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_activation yaw(::mini_pupper_interfaces::msg::Command::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return Init_Command_activation(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_roll
{
public:
  explicit Init_Command_roll(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_yaw roll(::mini_pupper_interfaces::msg::Command::_roll_type arg)
  {
    msg_.roll = std::move(arg);
    return Init_Command_yaw(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_pitch
{
public:
  explicit Init_Command_pitch(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_roll pitch(::mini_pupper_interfaces::msg::Command::_pitch_type arg)
  {
    msg_.pitch = std::move(arg);
    return Init_Command_roll(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_height
{
public:
  explicit Init_Command_height(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_pitch height(::mini_pupper_interfaces::msg::Command::_height_type arg)
  {
    msg_.height = std::move(arg);
    return Init_Command_pitch(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_yaw_rate
{
public:
  explicit Init_Command_yaw_rate(::mini_pupper_interfaces::msg::Command & msg)
  : msg_(msg)
  {}
  Init_Command_height yaw_rate(::mini_pupper_interfaces::msg::Command::_yaw_rate_type arg)
  {
    msg_.yaw_rate = std::move(arg);
    return Init_Command_height(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

class Init_Command_horizontal_velocity
{
public:
  Init_Command_horizontal_velocity()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Command_yaw_rate horizontal_velocity(::mini_pupper_interfaces::msg::Command::_horizontal_velocity_type arg)
  {
    msg_.horizontal_velocity = std::move(arg);
    return Init_Command_yaw_rate(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Command msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::mini_pupper_interfaces::msg::Command>()
{
  return mini_pupper_interfaces::msg::builder::Init_Command_horizontal_velocity();
}

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__BUILDER_HPP_
