// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from mini_pupper_interfaces:msg/Command.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__STRUCT_H_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'legs_location'
#include "mini_pupper_interfaces/msg/detail/matrix3x4__struct.h"

/// Struct defined in msg/Command in the package mini_pupper_interfaces.
/**
  * Horizontal velocity (2D vector)
 */
typedef struct mini_pupper_interfaces__msg__Command
{
  double horizontal_velocity[2];
  /// Yaw rate
  double yaw_rate;
  /// Height
  double height;
  /// Orientation (pitch, roll, yaw)
  double pitch;
  double roll;
  double yaw;
  /// Activation
  int32_t activation;
  /// For dancing
  mini_pupper_interfaces__msg__Matrix3x4 legs_location;
  /// Events
  bool hop_event;
  bool trot_event;
  bool activate_event;
  bool dance_activate_event;
  bool pseudo_dance_event;
} mini_pupper_interfaces__msg__Command;

// Struct for a sequence of mini_pupper_interfaces__msg__Command.
typedef struct mini_pupper_interfaces__msg__Command__Sequence
{
  mini_pupper_interfaces__msg__Command * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} mini_pupper_interfaces__msg__Command__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__COMMAND__STRUCT_H_
