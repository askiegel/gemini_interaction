// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from mini_pupper_interfaces:msg/Tracking.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__BUILDER_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "mini_pupper_interfaces/msg/detail/tracking__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace mini_pupper_interfaces
{

namespace msg
{

namespace builder
{

class Init_Tracking_track_id
{
public:
  explicit Init_Tracking_track_id(::mini_pupper_interfaces::msg::Tracking & msg)
  : msg_(msg)
  {}
  ::mini_pupper_interfaces::msg::Tracking track_id(::mini_pupper_interfaces::msg::Tracking::_track_id_type arg)
  {
    msg_.track_id = std::move(arg);
    return std::move(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Tracking msg_;
};

class Init_Tracking_bounding_area
{
public:
  explicit Init_Tracking_bounding_area(::mini_pupper_interfaces::msg::Tracking & msg)
  : msg_(msg)
  {}
  Init_Tracking_track_id bounding_area(::mini_pupper_interfaces::msg::Tracking::_bounding_area_type arg)
  {
    msg_.bounding_area = std::move(arg);
    return Init_Tracking_track_id(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Tracking msg_;
};

class Init_Tracking_top_y
{
public:
  explicit Init_Tracking_top_y(::mini_pupper_interfaces::msg::Tracking & msg)
  : msg_(msg)
  {}
  Init_Tracking_bounding_area top_y(::mini_pupper_interfaces::msg::Tracking::_top_y_type arg)
  {
    msg_.top_y = std::move(arg);
    return Init_Tracking_bounding_area(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Tracking msg_;
};

class Init_Tracking_center_x
{
public:
  explicit Init_Tracking_center_x(::mini_pupper_interfaces::msg::Tracking & msg)
  : msg_(msg)
  {}
  Init_Tracking_top_y center_x(::mini_pupper_interfaces::msg::Tracking::_center_x_type arg)
  {
    msg_.center_x = std::move(arg);
    return Init_Tracking_top_y(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Tracking msg_;
};

class Init_Tracking_confidence
{
public:
  Init_Tracking_confidence()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Tracking_center_x confidence(::mini_pupper_interfaces::msg::Tracking::_confidence_type arg)
  {
    msg_.confidence = std::move(arg);
    return Init_Tracking_center_x(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::Tracking msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::mini_pupper_interfaces::msg::Tracking>()
{
  return mini_pupper_interfaces::msg::builder::Init_Tracking_confidence();
}

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__BUILDER_HPP_
