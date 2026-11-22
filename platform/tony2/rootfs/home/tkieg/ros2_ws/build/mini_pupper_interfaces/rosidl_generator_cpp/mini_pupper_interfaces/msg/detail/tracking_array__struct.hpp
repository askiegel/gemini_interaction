// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from mini_pupper_interfaces:msg/TrackingArray.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__STRUCT_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'tracks'
#include "mini_pupper_interfaces/msg/detail/tracking__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__mini_pupper_interfaces__msg__TrackingArray __attribute__((deprecated))
#else
# define DEPRECATED__mini_pupper_interfaces__msg__TrackingArray __declspec(deprecated)
#endif

namespace mini_pupper_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct TrackingArray_
{
  using Type = TrackingArray_<ContainerAllocator>;

  explicit TrackingArray_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_init;
  }

  explicit TrackingArray_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_init;
    (void)_alloc;
  }

  // field types and members
  using _tracks_type =
    std::vector<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>>>;
  _tracks_type tracks;

  // setters for named parameter idiom
  Type & set__tracks(
    const std::vector<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<mini_pupper_interfaces::msg::Tracking_<ContainerAllocator>>> & _arg)
  {
    this->tracks = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator> *;
  using ConstRawPtr =
    const mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__mini_pupper_interfaces__msg__TrackingArray
    std::shared_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__mini_pupper_interfaces__msg__TrackingArray
    std::shared_ptr<mini_pupper_interfaces::msg::TrackingArray_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const TrackingArray_ & other) const
  {
    if (this->tracks != other.tracks) {
      return false;
    }
    return true;
  }
  bool operator!=(const TrackingArray_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct TrackingArray_

// alias to use template instance with default allocator
using TrackingArray =
  mini_pupper_interfaces::msg::TrackingArray_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__STRUCT_HPP_
