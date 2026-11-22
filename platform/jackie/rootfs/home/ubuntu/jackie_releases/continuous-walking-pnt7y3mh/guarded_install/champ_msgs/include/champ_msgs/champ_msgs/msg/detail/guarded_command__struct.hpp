// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from champ_msgs:msg/GuardedCommand.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__STRUCT_HPP_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'velocity'
#include "geometry_msgs/msg/detail/twist__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__champ_msgs__msg__GuardedCommand __attribute__((deprecated))
#else
# define DEPRECATED__champ_msgs__msg__GuardedCommand __declspec(deprecated)
#endif

namespace champ_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct GuardedCommand_
{
  using Type = GuardedCommand_<ContainerAllocator>;

  explicit GuardedCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : velocity(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->operation = 0;
      this->controller_session = "";
      this->host_boot_id = "";
      this->bridge_epoch = "";
      this->generation = 0ull;
      this->sequence = 0ull;
      this->issued_ns = 0ll;
      this->start_ns = 0ll;
      this->deadline_ns = 0ll;
      this->previous_generation = 0ull;
      this->source_stamp_ns = 0ll;
      this->guidance_scope = "";
      this->producer_session = "";
    }
  }

  explicit GuardedCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : controller_session(_alloc),
    host_boot_id(_alloc),
    bridge_epoch(_alloc),
    velocity(_alloc, _init),
    guidance_scope(_alloc),
    producer_session(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->operation = 0;
      this->controller_session = "";
      this->host_boot_id = "";
      this->bridge_epoch = "";
      this->generation = 0ull;
      this->sequence = 0ull;
      this->issued_ns = 0ll;
      this->start_ns = 0ll;
      this->deadline_ns = 0ll;
      this->previous_generation = 0ull;
      this->source_stamp_ns = 0ll;
      this->guidance_scope = "";
      this->producer_session = "";
    }
  }

  // field types and members
  using _operation_type =
    uint8_t;
  _operation_type operation;
  using _controller_session_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _controller_session_type controller_session;
  using _host_boot_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _host_boot_id_type host_boot_id;
  using _bridge_epoch_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _bridge_epoch_type bridge_epoch;
  using _generation_type =
    uint64_t;
  _generation_type generation;
  using _sequence_type =
    uint64_t;
  _sequence_type sequence;
  using _issued_ns_type =
    int64_t;
  _issued_ns_type issued_ns;
  using _start_ns_type =
    int64_t;
  _start_ns_type start_ns;
  using _deadline_ns_type =
    int64_t;
  _deadline_ns_type deadline_ns;
  using _velocity_type =
    geometry_msgs::msg::Twist_<ContainerAllocator>;
  _velocity_type velocity;
  using _previous_generation_type =
    uint64_t;
  _previous_generation_type previous_generation;
  using _source_stamp_ns_type =
    int64_t;
  _source_stamp_ns_type source_stamp_ns;
  using _guidance_scope_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _guidance_scope_type guidance_scope;
  using _producer_session_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _producer_session_type producer_session;

  // setters for named parameter idiom
  Type & set__operation(
    const uint8_t & _arg)
  {
    this->operation = _arg;
    return *this;
  }
  Type & set__controller_session(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->controller_session = _arg;
    return *this;
  }
  Type & set__host_boot_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->host_boot_id = _arg;
    return *this;
  }
  Type & set__bridge_epoch(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->bridge_epoch = _arg;
    return *this;
  }
  Type & set__generation(
    const uint64_t & _arg)
  {
    this->generation = _arg;
    return *this;
  }
  Type & set__sequence(
    const uint64_t & _arg)
  {
    this->sequence = _arg;
    return *this;
  }
  Type & set__issued_ns(
    const int64_t & _arg)
  {
    this->issued_ns = _arg;
    return *this;
  }
  Type & set__start_ns(
    const int64_t & _arg)
  {
    this->start_ns = _arg;
    return *this;
  }
  Type & set__deadline_ns(
    const int64_t & _arg)
  {
    this->deadline_ns = _arg;
    return *this;
  }
  Type & set__velocity(
    const geometry_msgs::msg::Twist_<ContainerAllocator> & _arg)
  {
    this->velocity = _arg;
    return *this;
  }
  Type & set__previous_generation(
    const uint64_t & _arg)
  {
    this->previous_generation = _arg;
    return *this;
  }
  Type & set__source_stamp_ns(
    const int64_t & _arg)
  {
    this->source_stamp_ns = _arg;
    return *this;
  }
  Type & set__guidance_scope(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->guidance_scope = _arg;
    return *this;
  }
  Type & set__producer_session(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->producer_session = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t SYNC =
    0u;
  static constexpr uint8_t START =
    1u;
  static constexpr uint8_t HEARTBEAT =
    2u;
  static constexpr uint8_t STOP =
    3u;
  static constexpr uint8_t EMERGENCY =
    4u;
  static constexpr uint8_t GUIDED_HANDOFF =
    5u;

  // pointer types
  using RawPtr =
    champ_msgs::msg::GuardedCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const champ_msgs::msg::GuardedCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      champ_msgs::msg::GuardedCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      champ_msgs::msg::GuardedCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__champ_msgs__msg__GuardedCommand
    std::shared_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__champ_msgs__msg__GuardedCommand
    std::shared_ptr<champ_msgs::msg::GuardedCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const GuardedCommand_ & other) const
  {
    if (this->operation != other.operation) {
      return false;
    }
    if (this->controller_session != other.controller_session) {
      return false;
    }
    if (this->host_boot_id != other.host_boot_id) {
      return false;
    }
    if (this->bridge_epoch != other.bridge_epoch) {
      return false;
    }
    if (this->generation != other.generation) {
      return false;
    }
    if (this->sequence != other.sequence) {
      return false;
    }
    if (this->issued_ns != other.issued_ns) {
      return false;
    }
    if (this->start_ns != other.start_ns) {
      return false;
    }
    if (this->deadline_ns != other.deadline_ns) {
      return false;
    }
    if (this->velocity != other.velocity) {
      return false;
    }
    if (this->previous_generation != other.previous_generation) {
      return false;
    }
    if (this->source_stamp_ns != other.source_stamp_ns) {
      return false;
    }
    if (this->guidance_scope != other.guidance_scope) {
      return false;
    }
    if (this->producer_session != other.producer_session) {
      return false;
    }
    return true;
  }
  bool operator!=(const GuardedCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct GuardedCommand_

// alias to use template instance with default allocator
using GuardedCommand =
  champ_msgs::msg::GuardedCommand_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t GuardedCommand_<ContainerAllocator>::SYNC;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t GuardedCommand_<ContainerAllocator>::START;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t GuardedCommand_<ContainerAllocator>::HEARTBEAT;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t GuardedCommand_<ContainerAllocator>::STOP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t GuardedCommand_<ContainerAllocator>::EMERGENCY;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t GuardedCommand_<ContainerAllocator>::GUIDED_HANDOFF;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace champ_msgs

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__STRUCT_HPP_
