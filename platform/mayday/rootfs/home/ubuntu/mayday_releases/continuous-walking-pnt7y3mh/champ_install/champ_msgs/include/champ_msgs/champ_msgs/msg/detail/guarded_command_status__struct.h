// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from champ_msgs:msg/GuardedCommandStatus.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__STRUCT_H_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'controller_session'
// Member 'host_boot_id'
// Member 'bridge_epoch'
// Member 'reason'
#include "rosidl_runtime_c/string.h"
// Member 'velocity'
#include "geometry_msgs/msg/detail/twist__struct.h"

// constants for array fields with an upper bound
// controller_session
enum
{
  champ_msgs__msg__GuardedCommandStatus__controller_session__MAX_STRING_SIZE = 64
};
// host_boot_id
enum
{
  champ_msgs__msg__GuardedCommandStatus__host_boot_id__MAX_STRING_SIZE = 64
};
// bridge_epoch
enum
{
  champ_msgs__msg__GuardedCommandStatus__bridge_epoch__MAX_STRING_SIZE = 64
};
// reason
enum
{
  champ_msgs__msg__GuardedCommandStatus__reason__MAX_STRING_SIZE = 96
};

/// Struct defined in msg/GuardedCommandStatus in the package champ_msgs.
typedef struct champ_msgs__msg__GuardedCommandStatus
{
  uint32_t protocol_version;
  rosidl_runtime_c__String controller_session;
  rosidl_runtime_c__String host_boot_id;
  rosidl_runtime_c__String bridge_epoch;
  int64_t evaluated_ns;
  uint64_t generation;
  uint64_t sequence;
  bool synchronized;
  bool active;
  bool gait_zero;
  int64_t deadline_ns;
  rosidl_runtime_c__String reason;
  uint8_t last_operation;
  uint64_t last_request_generation;
  uint64_t last_request_sequence;
  int64_t last_request_issued_ns;
  bool last_request_accepted;
  geometry_msgs__msg__Twist velocity;
  bool guided_handoff_supported;
} champ_msgs__msg__GuardedCommandStatus;

// Struct for a sequence of champ_msgs__msg__GuardedCommandStatus.
typedef struct champ_msgs__msg__GuardedCommandStatus__Sequence
{
  champ_msgs__msg__GuardedCommandStatus * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} champ_msgs__msg__GuardedCommandStatus__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND_STATUS__STRUCT_H_
