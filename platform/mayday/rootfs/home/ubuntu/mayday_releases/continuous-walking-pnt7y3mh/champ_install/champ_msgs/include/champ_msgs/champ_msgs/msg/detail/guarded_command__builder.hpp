// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from champ_msgs:msg/GuardedCommand.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__BUILDER_HPP_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "champ_msgs/msg/detail/guarded_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace champ_msgs
{

namespace msg
{

namespace builder
{

class Init_GuardedCommand_producer_session
{
public:
  explicit Init_GuardedCommand_producer_session(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  ::champ_msgs::msg::GuardedCommand producer_session(::champ_msgs::msg::GuardedCommand::_producer_session_type arg)
  {
    msg_.producer_session = std::move(arg);
    return std::move(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_guidance_scope
{
public:
  explicit Init_GuardedCommand_guidance_scope(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_producer_session guidance_scope(::champ_msgs::msg::GuardedCommand::_guidance_scope_type arg)
  {
    msg_.guidance_scope = std::move(arg);
    return Init_GuardedCommand_producer_session(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_source_stamp_ns
{
public:
  explicit Init_GuardedCommand_source_stamp_ns(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_guidance_scope source_stamp_ns(::champ_msgs::msg::GuardedCommand::_source_stamp_ns_type arg)
  {
    msg_.source_stamp_ns = std::move(arg);
    return Init_GuardedCommand_guidance_scope(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_previous_generation
{
public:
  explicit Init_GuardedCommand_previous_generation(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_source_stamp_ns previous_generation(::champ_msgs::msg::GuardedCommand::_previous_generation_type arg)
  {
    msg_.previous_generation = std::move(arg);
    return Init_GuardedCommand_source_stamp_ns(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_velocity
{
public:
  explicit Init_GuardedCommand_velocity(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_previous_generation velocity(::champ_msgs::msg::GuardedCommand::_velocity_type arg)
  {
    msg_.velocity = std::move(arg);
    return Init_GuardedCommand_previous_generation(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_deadline_ns
{
public:
  explicit Init_GuardedCommand_deadline_ns(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_velocity deadline_ns(::champ_msgs::msg::GuardedCommand::_deadline_ns_type arg)
  {
    msg_.deadline_ns = std::move(arg);
    return Init_GuardedCommand_velocity(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_start_ns
{
public:
  explicit Init_GuardedCommand_start_ns(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_deadline_ns start_ns(::champ_msgs::msg::GuardedCommand::_start_ns_type arg)
  {
    msg_.start_ns = std::move(arg);
    return Init_GuardedCommand_deadline_ns(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_issued_ns
{
public:
  explicit Init_GuardedCommand_issued_ns(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_start_ns issued_ns(::champ_msgs::msg::GuardedCommand::_issued_ns_type arg)
  {
    msg_.issued_ns = std::move(arg);
    return Init_GuardedCommand_start_ns(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_sequence
{
public:
  explicit Init_GuardedCommand_sequence(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_issued_ns sequence(::champ_msgs::msg::GuardedCommand::_sequence_type arg)
  {
    msg_.sequence = std::move(arg);
    return Init_GuardedCommand_issued_ns(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_generation
{
public:
  explicit Init_GuardedCommand_generation(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_sequence generation(::champ_msgs::msg::GuardedCommand::_generation_type arg)
  {
    msg_.generation = std::move(arg);
    return Init_GuardedCommand_sequence(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_bridge_epoch
{
public:
  explicit Init_GuardedCommand_bridge_epoch(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_generation bridge_epoch(::champ_msgs::msg::GuardedCommand::_bridge_epoch_type arg)
  {
    msg_.bridge_epoch = std::move(arg);
    return Init_GuardedCommand_generation(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_host_boot_id
{
public:
  explicit Init_GuardedCommand_host_boot_id(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_bridge_epoch host_boot_id(::champ_msgs::msg::GuardedCommand::_host_boot_id_type arg)
  {
    msg_.host_boot_id = std::move(arg);
    return Init_GuardedCommand_bridge_epoch(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_controller_session
{
public:
  explicit Init_GuardedCommand_controller_session(::champ_msgs::msg::GuardedCommand & msg)
  : msg_(msg)
  {}
  Init_GuardedCommand_host_boot_id controller_session(::champ_msgs::msg::GuardedCommand::_controller_session_type arg)
  {
    msg_.controller_session = std::move(arg);
    return Init_GuardedCommand_host_boot_id(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

class Init_GuardedCommand_operation
{
public:
  Init_GuardedCommand_operation()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_GuardedCommand_controller_session operation(::champ_msgs::msg::GuardedCommand::_operation_type arg)
  {
    msg_.operation = std::move(arg);
    return Init_GuardedCommand_controller_session(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::champ_msgs::msg::GuardedCommand>()
{
  return champ_msgs::msg::builder::Init_GuardedCommand_operation();
}

}  // namespace champ_msgs

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__BUILDER_HPP_
