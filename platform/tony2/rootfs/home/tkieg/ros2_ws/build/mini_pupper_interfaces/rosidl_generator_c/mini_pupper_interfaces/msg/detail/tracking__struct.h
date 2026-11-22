// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from mini_pupper_interfaces:msg/Tracking.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__STRUCT_H_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'track_id'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/Tracking in the package mini_pupper_interfaces.
typedef struct mini_pupper_interfaces__msg__Tracking
{
  float confidence;
  /// Normalized x-position (0=left, 1=right)
  float center_x;
  /// Normalized y-position (0=top, 1=bottom)
  float top_y;
  /// Normalized area
  float bounding_area;
  /// Unique ID for tracking (optional, -1 if not tracked)
  rosidl_runtime_c__String track_id;
} mini_pupper_interfaces__msg__Tracking;

// Struct for a sequence of mini_pupper_interfaces__msg__Tracking.
typedef struct mini_pupper_interfaces__msg__Tracking__Sequence
{
  mini_pupper_interfaces__msg__Tracking * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} mini_pupper_interfaces__msg__Tracking__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING__STRUCT_H_
