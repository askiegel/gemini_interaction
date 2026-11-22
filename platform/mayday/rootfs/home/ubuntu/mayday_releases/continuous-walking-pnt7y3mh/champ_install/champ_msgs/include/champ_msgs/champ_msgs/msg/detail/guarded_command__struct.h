// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from champ_msgs:msg/GuardedCommand.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__STRUCT_H_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Constant 'SYNC'.
enum
{
  champ_msgs__msg__GuardedCommand__SYNC = 0
};

/// Constant 'START'.
enum
{
  champ_msgs__msg__GuardedCommand__START = 1
};

/// Constant 'HEARTBEAT'.
enum
{
  champ_msgs__msg__GuardedCommand__HEARTBEAT = 2
};

/// Constant 'STOP'.
enum
{
  champ_msgs__msg__GuardedCommand__STOP = 3
};

/// Constant 'EMERGENCY'.
enum
{
  champ_msgs__msg__GuardedCommand__EMERGENCY = 4
};

/// Constant 'GUIDED_HANDOFF'.
/**
  * Guided handoff is independently bounded; HEARTBEAT never mutates a command.
 */
enum
{
  champ_msgs__msg__GuardedCommand__GUIDED_HANDOFF = 5
};

// Include directives for member types
// Member 'controller_session'
// Member 'host_boot_id'
// Member 'bridge_epoch'
// Member 'guidance_scope'
// Member 'producer_session'
#include "rosidl_runtime_c/string.h"
// Member 'velocity'
#include "geometry_msgs/msg/detail/twist__struct.h"

// constants for array fields with an upper bound
// controller_session
enum
{
  champ_msgs__msg__GuardedCommand__controller_session__MAX_STRING_SIZE = 64
};
// host_boot_id
enum
{
  champ_msgs__msg__GuardedCommand__host_boot_id__MAX_STRING_SIZE = 64
};
// bridge_epoch
enum
{
  champ_msgs__msg__GuardedCommand__bridge_epoch__MAX_STRING_SIZE = 64
};
// guidance_scope
enum
{
  champ_msgs__msg__GuardedCommand__guidance_scope__MAX_STRING_SIZE = 64
};
// producer_session
enum
{
  champ_msgs__msg__GuardedCommand__producer_session__MAX_STRING_SIZE = 64
};

/// Struct defined in msg/GuardedCommand in the package champ_msgs.
/**
  * Same-host CLOCK_MONOTONIC nanoseconds; paired offline protocol v1.
 */
typedef struct champ_msgs__msg__GuardedCommand
{
  uint8_t operation;
  rosidl_runtime_c__String controller_session;
  rosidl_runtime_c__String host_boot_id;
  rosidl_runtime_c__String bridge_epoch;
  uint64_t generation;
  uint64_t sequence;
  int64_t issued_ns;
  int64_t start_ns;
  int64_t deadline_ns;
  geometry_msgs__msg__Twist velocity;
  uint64_t previous_generation;
  int64_t source_stamp_ns;
  rosidl_runtime_c__String guidance_scope;
  rosidl_runtime_c__String producer_session;
} champ_msgs__msg__GuardedCommand;

// Struct for a sequence of champ_msgs__msg__GuardedCommand.
typedef struct champ_msgs__msg__GuardedCommand__Sequence
{
  champ_msgs__msg__GuardedCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} champ_msgs__msg__GuardedCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__STRUCT_H_
