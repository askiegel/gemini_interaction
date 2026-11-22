// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from mini_pupper_interfaces:msg/Matrix3x4.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__STRUCT_HPP_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__mini_pupper_interfaces__msg__Matrix3x4 __attribute__((deprecated))
#else
# define DEPRECATED__mini_pupper_interfaces__msg__Matrix3x4 __declspec(deprecated)
#endif

namespace mini_pupper_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Matrix3x4_
{
  using Type = Matrix3x4_<ContainerAllocator>;

  explicit Matrix3x4_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<double, 4>::iterator, double>(this->row1.begin(), this->row1.end(), 0.0);
      std::fill<typename std::array<double, 4>::iterator, double>(this->row2.begin(), this->row2.end(), 0.0);
      std::fill<typename std::array<double, 4>::iterator, double>(this->row3.begin(), this->row3.end(), 0.0);
    }
  }

  explicit Matrix3x4_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : row1(_alloc),
    row2(_alloc),
    row3(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<double, 4>::iterator, double>(this->row1.begin(), this->row1.end(), 0.0);
      std::fill<typename std::array<double, 4>::iterator, double>(this->row2.begin(), this->row2.end(), 0.0);
      std::fill<typename std::array<double, 4>::iterator, double>(this->row3.begin(), this->row3.end(), 0.0);
    }
  }

  // field types and members
  using _row1_type =
    std::array<double, 4>;
  _row1_type row1;
  using _row2_type =
    std::array<double, 4>;
  _row2_type row2;
  using _row3_type =
    std::array<double, 4>;
  _row3_type row3;

  // setters for named parameter idiom
  Type & set__row1(
    const std::array<double, 4> & _arg)
  {
    this->row1 = _arg;
    return *this;
  }
  Type & set__row2(
    const std::array<double, 4> & _arg)
  {
    this->row2 = _arg;
    return *this;
  }
  Type & set__row3(
    const std::array<double, 4> & _arg)
  {
    this->row3 = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator> *;
  using ConstRawPtr =
    const mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__mini_pupper_interfaces__msg__Matrix3x4
    std::shared_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__mini_pupper_interfaces__msg__Matrix3x4
    std::shared_ptr<mini_pupper_interfaces::msg::Matrix3x4_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Matrix3x4_ & other) const
  {
    if (this->row1 != other.row1) {
      return false;
    }
    if (this->row2 != other.row2) {
      return false;
    }
    if (this->row3 != other.row3) {
      return false;
    }
    return true;
  }
  bool operator!=(const Matrix3x4_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Matrix3x4_

// alias to use template instance with default allocator
using Matrix3x4 =
  mini_pupper_interfaces::msg::Matrix3x4_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace mini_pupper_interfaces

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__STRUCT_HPP_
