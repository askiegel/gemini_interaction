// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from mini_pupper_interfaces:msg/Tracking.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__STRUCT_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__mini_pupper_interfaces__msg__Tracking __attribute__((deprecated))
#else
# define DEPRECATED__mini_pupper_interfaces__msg__Tracking __declspec(deprecated)
#endif

namespace mini_pupper_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Tracking_
{
  using Type = Tracking_<ContainerAllocator>;

  explicit Tracking_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->confidence = 0.0f;
      this->center_x = 0.0f;
      this->top_y = 0.0f;
      this->bounding_area = 0.0f;
      this->track_id = "";
    }
  }

  explicit Tracking_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : track_id(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->confidence = 0.0f;
      this->center_x = 0.0f;
      this->top_y = 0.0f;
      this->bounding_area = 0.0f;
      this->track_id = "";
    }
  }

  // field types and members
  using _confidence_type =
    float;
  _confidence_type confidence;
  using _center_x_type =
    float;
  _center_x_type center_x;
  using _top_y_type =
    float;
  _top_y_type top_y;
  using _bounding_area_type =
    float;
  _bounding_area_type bounding_area;
  using _track_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _track_id_type track_id;

  // setters for named parameter idiom
  Type & set__confidence(
    const float & _arg)
  {
    this->confidence = _arg;
    return *this;
  }
  Type & set__center_x(
    const float & _arg)
  {
    this->center_x = _arg;
    return *this;
  }
  Type & set__top_y(
    const float & _arg)
  {
    this->top_y = _arg;
    return *this;
  }
  Type & set__bounding_area(
    const float & _arg)
  {
    this->bounding_area = _arg;
    return *this;
  }
  Type & set__track_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->track_id = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    mini_pupper_interfaces::msg::Tracking_<ContainerAllocator> *;
  using ConstRawPtr =
    const mini_pupper_interfaces::msg::Tracking_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__mini_pupper_interfaces__msg__Tracking
    std::shared_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__mini_pupper_interfaces__msg__Tracking
    std::shared_ptr<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Tracking_ & other) const
  {
    if (this->confidence != other.confidence) {
      return false;
    }
    if (this->center_x != other.center_x) {
      return false;
    }
    if (this->top_y != other.top_y) {
      return false;
    }
    if (this->bounding_area != other.bounding_area) {
      return false;
    }
    if (this->track_id != other.track_id) {
      return false;
    }
    return true;
  }
  bool operator!=(const Tracking_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Tracking_

// alias to use template instance with default allocator
using Tracking =
  mini_pupper_interfaces::msg::Tracking_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__STRUCT_HPP_
