// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from mini_pupper_interfaces:msg/Command.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__STRUCT_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'legs_location'
#include "mini_pupper_interfaces/msg/detail/matrix3x4__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__mini_pupper_interfaces__msg__Command __attribute__((deprecated))
#else
# define DEPRECATED__mini_pupper_interfaces__msg__Command __declspec(deprecated)
#endif

namespace mini_pupper_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Command_
{
  using Type = Command_<ContainerAllocator>;

  explicit Command_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : legs_location(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<double, 2>::iterator, double>(this->horizontal_velocity.begin(), this->horizontal_velocity.end(), 0.0);
      this->yaw_rate = 0.0;
      this->height = 0.0;
      this->pitch = 0.0;
      this->roll = 0.0;
      this->yaw = 0.0;
      this->activation = 0l;
      this->hop_event = false;
      this->trot_event = false;
      this->activate_event = false;
      this->dance_activate_event = false;
      this->pseudo_dance_event = false;
    }
  }

  explicit Command_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : horizontal_velocity(_alloc),
    legs_location(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<double, 2>::iterator, double>(this->horizontal_velocity.begin(), this->horizontal_velocity.end(), 0.0);
      this->yaw_rate = 0.0;
      this->height = 0.0;
      this->pitch = 0.0;
      this->roll = 0.0;
      this->yaw = 0.0;
      this->activation = 0l;
      this->hop_event = false;
      this->trot_event = false;
      this->activate_event = false;
      this->dance_activate_event = false;
      this->pseudo_dance_event = false;
    }
  }

  // field types and members
  using _horizontal_velocity_type =
    std::array<double, 2>;
  _horizontal_velocity_type horizontal_velocity;
  using _yaw_rate_type =
    double;
  _yaw_rate_type yaw_rate;
  using _height_type =
    double;
  _height_type height;
  using _pitch_type =
    double;
  _pitch_type pitch;
  using _roll_type =
    double;
  _roll_type roll;
  using _yaw_type =
    double;
  _yaw_type yaw;
  using _activation_type =
    int32_t;
  _activation_type activation;
  using _legs_location_type =
    mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator>;
  _legs_location_type legs_location;
  using _hop_event_type =
    bool;
  _hop_event_type hop_event;
  using _trot_event_type =
    bool;
  _trot_event_type trot_event;
  using _activate_event_type =
    bool;
  _activate_event_type activate_event;
  using _dance_activate_event_type =
    bool;
  _dance_activate_event_type dance_activate_event;
  using _pseudo_dance_event_type =
    bool;
  _pseudo_dance_event_type pseudo_dance_event;

  // setters for named parameter idiom
  Type & set__horizontal_velocity(
    const std::array<double, 2> & _arg)
  {
    this->horizontal_velocity = _arg;
    return *this;
  }
  Type & set__yaw_rate(
    const double & _arg)
  {
    this->yaw_rate = _arg;
    return *this;
  }
  Type & set__height(
    const double & _arg)
  {
    this->height = _arg;
    return *this;
  }
  Type & set__pitch(
    const double & _arg)
  {
    this->pitch = _arg;
    return *this;
  }
  Type & set__roll(
    const double & _arg)
  {
    this->roll = _arg;
    return *this;
  }
  Type & set__yaw(
    const double & _arg)
  {
    this->yaw = _arg;
    return *this;
  }
  Type & set__activation(
    const int32_t & _arg)
  {
    this->activation = _arg;
    return *this;
  }
  Type & set__legs_location(
    const mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator> & _arg)
  {
    this->legs_location = _arg;
    return *this;
  }
  Type & set__hop_event(
    const bool & _arg)
  {
    this->hop_event = _arg;
    return *this;
  }
  Type & set__trot_event(
    const bool & _arg)
  {
    this->trot_event = _arg;
    return *this;
  }
  Type & set__activate_event(
    const bool & _arg)
  {
    this->activate_event = _arg;
    return *this;
  }
  Type & set__dance_activate_event(
    const bool & _arg)
  {
    this->dance_activate_event = _arg;
    return *this;
  }
  Type & set__pseudo_dance_event(
    const bool & _arg)
  {
    this->pseudo_dance_event = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    mini_pupper_interfaces::msg::Command_<ContainerAllocator> *;
  using ConstRawPtr =
    const mini_pupper_interfaces::msg::Command_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::Command_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::Command_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__mini_pupper_interfaces__msg__Command
    std::shared_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__mini_pupper_interfaces__msg__Command
    std::shared_ptr<mini_pupper_interfaces::msg::Command_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Command_ & other) const
  {
    if (this->horizontal_velocity != other.horizontal_velocity) {
      return false;
    }
    if (this->yaw_rate != other.yaw_rate) {
      return false;
    }
    if (this->height != other.height) {
      return false;
    }
    if (this->pitch != other.pitch) {
      return false;
    }
    if (this->roll != other.roll) {
      return false;
    }
    if (this->yaw != other.yaw) {
      return false;
    }
    if (this->activation != other.activation) {
      return false;
    }
    if (this->legs_location != other.legs_location) {
      return false;
    }
    if (this->hop_event != other.hop_event) {
      return false;
    }
    if (this->trot_event != other.trot_event) {
      return false;
    }
    if (this->activate_event != other.activate_event) {
      return false;
    }
    if (this->dance_activate_event != other.dance_activate_event) {
      return false;
    }
    if (this->pseudo_dance_event != other.pseudo_dance_event) {
      return false;
    }
    return true;
  }
  bool operator!=(const Command_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Command_

// alias to use template instance with default allocator
using Command =
  mini_pupper_interfaces::msg::Command_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__STRUCT_HPP_
