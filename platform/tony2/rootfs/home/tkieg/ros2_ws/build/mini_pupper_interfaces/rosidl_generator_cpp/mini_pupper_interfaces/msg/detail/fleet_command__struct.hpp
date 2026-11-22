// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from mini_pupper_interfaces:msg/FleetCommand.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__STRUCT_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__mini_pupper_interfaces__msg__FleetCommand __attribute__((deprecated))
#else
# define DEPRECATED__mini_pupper_interfaces__msg__FleetCommand __declspec(deprecated)
#endif

namespace mini_pupper_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct FleetCommand_
{
  using Type = FleetCommand_<ContainerAllocator>;

  explicit FleetCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->target_heading = 0.0;
      this->forward_velocity = 0.0;
      this->angular_velocity = 0.0;
    }
  }

  explicit FleetCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->target_heading = 0.0;
      this->forward_velocity = 0.0;
      this->angular_velocity = 0.0;
    }
  }

  // field types and members
  using _stamp_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _stamp_type stamp;
  using _target_heading_type =
    double;
  _target_heading_type target_heading;
  using _forward_velocity_type =
    double;
  _forward_velocity_type forward_velocity;
  using _angular_velocity_type =
    double;
  _angular_velocity_type angular_velocity;

  // setters for named parameter idiom
  Type & set__stamp(
    const builtin_interfaces::msg::Time_<ContainerAllocator> & _arg)
  {
    this->stamp = _arg;
    return *this;
  }
  Type & set__target_heading(
    const double & _arg)
  {
    this->target_heading = _arg;
    return *this;
  }
  Type & set__forward_velocity(
    const double & _arg)
  {
    this->forward_velocity = _arg;
    return *this;
  }
  Type & set__angular_velocity(
    const double & _arg)
  {
    this->angular_velocity = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__mini_pupper_interfaces__msg__FleetCommand
    std::shared_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__mini_pupper_interfaces__msg__FleetCommand
    std::shared_ptr<mini_pupper_interfaces::msg::FleetCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const FleetCommand_ & other) const
  {
    if (this->stamp != other.stamp) {
      return false;
    }
    if (this->target_heading != other.target_heading) {
      return false;
    }
    if (this->forward_velocity != other.forward_velocity) {
      return false;
    }
    if (this->angular_velocity != other.angular_velocity) {
      return false;
    }
    return true;
  }
  bool operator!=(const FleetCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct FleetCommand_

// alias to use template instance with default allocator
using FleetCommand =
  mini_pupper_interfaces::msg::FleetCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__STRUCT_HPP_
