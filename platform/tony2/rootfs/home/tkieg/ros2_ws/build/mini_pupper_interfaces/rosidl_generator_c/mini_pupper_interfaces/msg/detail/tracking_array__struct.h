// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from mini_pupper_interfaces:msg/TrackingArray.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__STRUCT_H_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'tracks'
#include "mini_pupper_interfaces/msg/detail/tracking__struct.h"

/// Struct defined in msg/TrackingArray in the package mini_pupper_interfaces.
typedef struct mini_pupper_interfaces__msg__TrackingArray
{
  mini_pupper_interfaces__msg__Tracking__Sequence tracks;
} mini_pupper_interfaces__msg__TrackingArray;

// Struct for a sequence of mini_pupper_interfaces__msg__TrackingArray.
typedef struct mini_pupper_interfaces__msg__TrackingArray__Sequence
{
  mini_pupper_interfaces__msg__TrackingArray * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} mini_pupper_interfaces__msg__TrackingArray__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__TRACKING_ARRAY__STRUCT_H_
