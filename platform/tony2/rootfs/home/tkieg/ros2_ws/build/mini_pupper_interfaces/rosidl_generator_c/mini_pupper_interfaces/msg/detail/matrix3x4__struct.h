// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from mini_pupper_interfaces:msg/Matrix3x4.idl
// generated code does not contain a copyright notice

#ifndef MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__STRUCT_H_
#define MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/Matrix3x4 in the package mini_pupper_interfaces.
typedef struct mini_pupper_interfaces__msg__Matrix3x4
{
  double row1[4];
  double row2[4];
  double row3[4];
} mini_pupper_interfaces__msg__Matrix3x4;

// Struct for a sequence of mini_pupper_interfaces__msg__Matrix3x4.
typedef struct mini_pupper_interfaces__msg__Matrix3x4__Sequence
{
  mini_pupper_interfaces__msg__Matrix3x4 * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} mini_pupper_interfaces__msg__Matrix3x4__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MINI_PUPPER_INTERFACES__MSG__DETAIL__MATRIX3X4__STRUCT_H_
