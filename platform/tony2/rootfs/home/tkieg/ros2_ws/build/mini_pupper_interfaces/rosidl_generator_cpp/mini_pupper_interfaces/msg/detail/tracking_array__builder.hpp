// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from mini_pupper_interfaces:msg/TrackingArray.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__BUILDER_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "mini_pupper_interfaces/msg/detail/tracking_array__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace mini_pupper_interfaces
{

namespace msg
{

namespace builder
{

class Init_TrackingArray_tracks
{
public:
  Init_TrackingArray_tracks()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::mini_pupper_interfaces::msg::TrackingArray tracks(::mini_pupper_interfaces::msg::TrackingArray::_tracks_type arg)
  {
    msg_.tracks = std::move(arg);
    return std::move(msg_);
  }

private:
  ::mini_pupper_interfaces::msg::TrackingArray msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::mini_pupper_interfaces::msg::TrackingArray>()
{
  return mini_pupper_interfaces::msg::builder::Init_TrackingArray_tracks();
}

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__BUILDER_HPP_
