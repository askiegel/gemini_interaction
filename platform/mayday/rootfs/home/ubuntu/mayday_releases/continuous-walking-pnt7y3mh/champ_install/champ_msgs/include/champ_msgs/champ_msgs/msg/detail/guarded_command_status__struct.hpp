// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from champ_msgs:msg/GuardedCommandStatus.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__STRUCT_HPP_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__STRUCT_HPP_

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
# define DEPRECATED__champ_msgs__msg__GuardedCommandStatus __attribute__((deprecated))
#else
# define DEPRECATED__champ_msgs__msg__GuardedCommandStatus __declspec(deprecated)
#endif

namespace champ_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct GuardedCommandStatus_
{
  using Type = GuardedCommandStatus_<ContainerAllocator>;

  explicit GuardedCommandStatus_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : velocity(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->protocol_version = 0ul;
      this->controller_session = "";
      this->host_boot_id = "";
      this->bridge_epoch = "";
      this->evaluated_ns = 0ll;
      this->generation = 0ull;
      this->sequence = 0ull;
      this->synchronized = false;
      this->active = false;
      this->gait_zero = false;
      this->deadline_ns = 0ll;
      this->reason = "";
      this->last_operation = 0;
      this->last_request_generation = 0ull;
      this->last_request_sequence = 0ull;
      this->last_request_issued_ns = 0ll;
      this->last_request_accepted = false;
      this->guided_handoff_supported = false;
    }
  }

  explicit GuardedCommandStatus_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : controller_session(_alloc),
    host_boot_id(_alloc),
    bridge_epoch(_alloc),
    reason(_alloc),
    velocity(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->protocol_version = 0ul;
      this->controller_session = "";
      this->host_boot_id = "";
      this->bridge_epoch = "";
      this->evaluated_ns = 0ll;
      this->generation = 0ull;
      this->sequence = 0ull;
      this->synchronized = false;
      this->active = false;
      this->gait_zero = false;
      this->deadline_ns = 0ll;
      this->reason = "";
      this->last_operation = 0;
      this->last_request_generation = 0ull;
      this->last_request_sequence = 0ull;
      this->last_request_issued_ns = 0ll;
      this->last_request_accepted = false;
      this->guided_handoff_supported = false;
    }
  }

  // field types and members
  using _protocol_version_type =
    uint32_t;
  _protocol_version_type protocol_version;
  using _controller_session_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _controller_session_type controller_session;
  using _host_boot_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _host_boot_id_type host_boot_id;
  using _bridge_epoch_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _bridge_epoch_type bridge_epoch;
  using _evaluated_ns_type =
    int64_t;
  _evaluated_ns_type evaluated_ns;
  using _generation_type =
    uint64_t;
  _generation_type generation;
  using _sequence_type =
    uint64_t;
  _sequence_type sequence;
  using _synchronized_type =
    bool;
  _synchronized_type synchronized;
  using _active_type =
    bool;
  _active_type active;
  using _gait_zero_type =
    bool;
  _gait_zero_type gait_zero;
  using _deadline_ns_type =
    int64_t;
  _deadline_ns_type deadline_ns;
  using _reason_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _reason_type reason;
  using _last_operation_type =
    uint8_t;
  _last_operation_type last_operation;
  using _last_request_generation_type =
    uint64_t;
  _last_request_generation_type last_request_generation;
  using _last_request_sequence_type =
    uint64_t;
  _last_request_sequence_type last_request_sequence;
  using _last_request_issued_ns_type =
    int64_t;
  _last_request_issued_ns_type last_request_issued_ns;
  using _last_request_accepted_type =
    bool;
  _last_request_accepted_type last_request_accepted;
  using _velocity_type =
    geometry_msgs::msg::Twist_<ContainerAllocator>;
  _velocity_type velocity;
  using _guided_handoff_supported_type =
    bool;
  _guided_handoff_supported_type guided_handoff_supported;

  // setters for named parameter idiom
  Type & set__protocol_version(
    const uint32_t & _arg)
  {
    this->protocol_version = _arg;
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
  Type & set__evaluated_ns(
    const int64_t & _arg)
  {
    this->evaluated_ns = _arg;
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
  Type & set__synchronized(
    const bool & _arg)
  {
    this->synchronized = _arg;
    return *this;
  }
  Type & set__active(
    const bool & _arg)
  {
    this->active = _arg;
    return *this;
  }
  Type & set__gait_zero(
    const bool & _arg)
  {
    this->gait_zero = _arg;
    return *this;
  }
  Type & set__deadline_ns(
    const int64_t & _arg)
  {
    this->deadline_ns = _arg;
    return *this;
  }
  Type & set__reason(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->reason = _arg;
    return *this;
  }
  Type & set__last_operation(
    const uint8_t & _arg)
  {
    this->last_operation = _arg;
    return *this;
  }
  Type & set__last_request_generation(
    const uint64_t & _arg)
  {
    this->last_request_generation = _arg;
    return *this;
  }
  Type & set__last_request_sequence(
    const uint64_t & _arg)
  {
    this->last_request_sequence = _arg;
    return *this;
  }
  Type & set__last_request_issued_ns(
    const int64_t & _arg)
  {
    this->last_request_issued_ns = _arg;
    return *this;
  }
  Type & set__last_request_accepted(
    const bool & _arg)
  {
    this->last_request_accepted = _arg;
    return *this;
  }
  Type & set__velocity(
    const geometry_msgs::msg::Twist_<ContainerAllocator> & _arg)
  {
    this->velocity = _arg;
    return *this;
  }
  Type & set__guided_handoff_supported(
    const bool & _arg)
  {
    this->guided_handoff_supported = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator> *;
  using ConstRawPtr =
    const champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__champ_msgs__msg__GuardedCommandStatus
    std::shared_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__champ_msgs__msg__GuardedCommandStatus
    std::shared_ptr<champ_msgs::msg::GuardedCommandStatus_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const GuardedCommandStatus_ & other) const
  {
    if (this->protocol_version != other.protocol_version) {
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
    if (this->evaluated_ns != other.evaluated_ns) {
      return false;
    }
    if (this->generation != other.generation) {
      return false;
    }
    if (this->sequence != other.sequence) {
      return false;
    }
    if (this->synchronized != other.synchronized) {
      return false;
    }
    if (this->active != other.active) {
      return false;
    }
    if (this->gait_zero != other.gait_zero) {
      return false;
    }
    if (this->deadline_ns != other.deadline_ns) {
      return false;
    }
    if (this->reason != other.reason) {
      return false;
    }
    if (this->last_operation != other.last_operation) {
      return false;
    }
    if (this->last_request_generation != other.last_request_generation) {
      return false;
    }
    if (this->last_request_sequence != other.last_request_sequence) {
      return false;
    }
    if (this->last_request_issued_ns != other.last_request_issued_ns) {
      return false;
    }
    if (this->last_request_accepted != other.last_request_accepted) {
      return false;
    }
    if (this->velocity != other.velocity) {
      return false;
    }
    if (this->guided_handoff_supported != other.guided_handoff_supported) {
      return false;
    }
    return true;
  }
  bool operator!=(const GuardedCommandStatus_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct GuardedCommandStatus_

// alias to use template instance with default allocator
using GuardedCommandStatus =
  champ_msgs::msg::GuardedCommandStatus_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace champ_msgs

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__STRUCT_HPP_
