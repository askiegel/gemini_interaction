// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from champ_msgs:msg/GuardedCommandStatus.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__BUILDER_HPP_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "champ_msgs/msg/detail/guarded_command_status__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace champ_msgs
{

namespace msg
{

namespace builder
{

class Init_GuardedCommandStatus_guided_handoff_supported
{
public:
  explicit Init_GuardedCommandStatus_guided_handoff_supported(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  ::champ_msgs::msg::GuardedCommandStatus guided_handoff_supported(::champ_msgs::msg::GuardedCommandStatus::_guided_handoff_supported_type arg)
  {
    msg_.guided_handoff_supported = std::move(arg);
    return std::move(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_velocity
{
public:
  explicit Init_GuardedCommandStatus_velocity(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_guided_handoff_supported velocity(::champ_msgs::msg::GuardedCommandStatus::_velocity_type arg)
  {
    msg_.velocity = std::move(arg);
    return Init_GuardedCommandStatus_guided_handoff_supported(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_last_request_accepted
{
public:
  explicit Init_GuardedCommandStatus_last_request_accepted(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_velocity last_request_accepted(::champ_msgs::msg::GuardedCommandStatus::_last_request_accepted_type arg)
  {
    msg_.last_request_accepted = std::move(arg);
    return Init_GuardedCommandStatus_velocity(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_last_request_issued_ns
{
public:
  explicit Init_GuardedCommandStatus_last_request_issued_ns(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_last_request_accepted last_request_issued_ns(::champ_msgs::msg::GuardedCommandStatus::_last_request_issued_ns_type arg)
  {
    msg_.last_request_issued_ns = std::move(arg);
    return Init_GuardedCommandStatus_last_request_accepted(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_last_request_sequence
{
public:
  explicit Init_GuardedCommandStatus_last_request_sequence(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_last_request_issued_ns last_request_sequence(::champ_msgs::msg::GuardedCommandStatus::_last_request_sequence_type arg)
  {
    msg_.last_request_sequence = std::move(arg);
    return Init_GuardedCommandStatus_last_request_issued_ns(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_last_request_generation
{
public:
  explicit Init_GuardedCommandStatus_last_request_generation(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_last_request_sequence last_request_generation(::champ_msgs::msg::GuardedCommandStatus::_last_request_generation_type arg)
  {
    msg_.last_request_generation = std::move(arg);
    return Init_GuardedCommandStatus_last_request_sequence(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_last_operation
{
public:
  explicit Init_GuardedCommandStatus_last_operation(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_last_request_generation last_operation(::champ_msgs::msg::GuardedCommandStatus::_last_operation_type arg)
  {
    msg_.last_operation = std::move(arg);
    return Init_GuardedCommandStatus_last_request_generation(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_reason
{
public:
  explicit Init_GuardedCommandStatus_reason(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_last_operation reason(::champ_msgs::msg::GuardedCommandStatus::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return Init_GuardedCommandStatus_last_operation(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_deadline_ns
{
public:
  explicit Init_GuardedCommandStatus_deadline_ns(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_reason deadline_ns(::champ_msgs::msg::GuardedCommandStatus::_deadline_ns_type arg)
  {
    msg_.deadline_ns = std::move(arg);
    return Init_GuardedCommandStatus_reason(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_gait_zero
{
public:
  explicit Init_GuardedCommandStatus_gait_zero(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_deadline_ns gait_zero(::champ_msgs::msg::GuardedCommandStatus::_gait_zero_type arg)
  {
    msg_.gait_zero = std::move(arg);
    return Init_GuardedCommandStatus_deadline_ns(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_active
{
public:
  explicit Init_GuardedCommandStatus_active(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_gait_zero active(::champ_msgs::msg::GuardedCommandStatus::_active_type arg)
  {
    msg_.active = std::move(arg);
    return Init_GuardedCommandStatus_gait_zero(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_synchronized
{
public:
  explicit Init_GuardedCommandStatus_synchronized(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_active synchronized(::champ_msgs::msg::GuardedCommandStatus::_synchronized_type arg)
  {
    msg_.synchronized = std::move(arg);
    return Init_GuardedCommandStatus_active(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_sequence
{
public:
  explicit Init_GuardedCommandStatus_sequence(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_synchronized sequence(::champ_msgs::msg::GuardedCommandStatus::_sequence_type arg)
  {
    msg_.sequence = std::move(arg);
    return Init_GuardedCommandStatus_synchronized(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_generation
{
public:
  explicit Init_GuardedCommandStatus_generation(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_sequence generation(::champ_msgs::msg::GuardedCommandStatus::_generation_type arg)
  {
    msg_.generation = std::move(arg);
    return Init_GuardedCommandStatus_sequence(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_evaluated_ns
{
public:
  explicit Init_GuardedCommandStatus_evaluated_ns(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_generation evaluated_ns(::champ_msgs::msg::GuardedCommandStatus::_evaluated_ns_type arg)
  {
    msg_.evaluated_ns = std::move(arg);
    return Init_GuardedCommandStatus_generation(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_bridge_epoch
{
public:
  explicit Init_GuardedCommandStatus_bridge_epoch(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_evaluated_ns bridge_epoch(::champ_msgs::msg::GuardedCommandStatus::_bridge_epoch_type arg)
  {
    msg_.bridge_epoch = std::move(arg);
    return Init_GuardedCommandStatus_evaluated_ns(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_host_boot_id
{
public:
  explicit Init_GuardedCommandStatus_host_boot_id(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_bridge_epoch host_boot_id(::champ_msgs::msg::GuardedCommandStatus::_host_boot_id_type arg)
  {
    msg_.host_boot_id = std::move(arg);
    return Init_GuardedCommandStatus_bridge_epoch(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_controller_session
{
public:
  explicit Init_GuardedCommandStatus_controller_session(::champ_msgs::msg::GuardedCommandStatus & msg)
  : msg_(msg)
  {}
  Init_GuardedCommandStatus_host_boot_id controller_session(::champ_msgs::msg::GuardedCommandStatus::_controller_session_type arg)
  {
    msg_.controller_session = std::move(arg);
    return Init_GuardedCommandStatus_host_boot_id(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

class Init_GuardedCommandStatus_protocol_version
{
public:
  Init_GuardedCommandStatus_protocol_version()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_GuardedCommandStatus_controller_session protocol_version(::champ_msgs::msg::GuardedCommandStatus::_protocol_version_type arg)
  {
    msg_.protocol_version = std::move(arg);
    return Init_GuardedCommandStatus_controller_session(msg_);
  }

private:
  ::champ_msgs::msg::GuardedCommandStatus msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::champ_msgs::msg::GuardedCommandStatus>()
{
  return champ_msgs::msg::builder::Init_GuardedCommandStatus_protocol_version();
}

}  // namespace champ_msgs

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__BUILDER_HPP_
