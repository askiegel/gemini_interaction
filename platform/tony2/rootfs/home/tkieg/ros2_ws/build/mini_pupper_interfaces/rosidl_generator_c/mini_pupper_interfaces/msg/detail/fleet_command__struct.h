// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from mini_pupper_interfaces:msg/FleetCommand.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__STRUCT_H_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"

/// Struct defined in msg/FleetCommand in the package mini_pupper_interfaces.
typedef struct mini_pupper_interfaces__msg__FleetCommand
{
  builtin_interfaces__msg__Time stamp;
  double target_heading;
  double forward_velocity;
  double angular_velocity;
} mini_pupper_interfaces__msg__FleetCommand;

// Struct for a sequence of mini_pupper_interfaces__msg__FleetCommand.
typedef struct mini_pupper_interfaces__msg__FleetCommand__Sequence
{
  mini_pupper_interfaces__msg__FleetCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} mini_pupper_interfaces__msg__FleetCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__FLEET_COMMAND__STRUCT_H_
