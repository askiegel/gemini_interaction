// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from champ_msgs:msg/GuardedCommand.idl
// generated code does not contain a copyright notice

#ifndef CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__FUNCTIONS_H_
#define CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "champ_msgs/msg/rosidl_generator_c__visibility_control.h"

#include "champ_msgs/msg/detail/guarded_command__struct.h"

/// Initialize msg/GuardedCommand message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * champ_msgs__msg__GuardedCommand
 * )) before or use
 * champ_msgs__msg__GuardedCommand__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
bool
champ_msgs__msg__GuardedCommand__init(champ_msgs__msg__GuardedCommand * msg);

/// Finalize msg/GuardedCommand message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
void
champ_msgs__msg__GuardedCommand__fini(champ_msgs__msg__GuardedCommand * msg);

/// Create msg/GuardedCommand message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * champ_msgs__msg__GuardedCommand__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
champ_msgs__msg__GuardedCommand *
champ_msgs__msg__GuardedCommand__create();

/// Destroy msg/GuardedCommand message.
/**
 * It calls
 * champ_msgs__msg__GuardedCommand__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
void
champ_msgs__msg__GuardedCommand__destroy(champ_msgs__msg__GuardedCommand * msg);

/// Check for msg/GuardedCommand message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
bool
champ_msgs__msg__GuardedCommand__are_equal(const champ_msgs__msg__GuardedCommand * lhs, const champ_msgs__msg__GuardedCommand * rhs);

/// Copy a msg/GuardedCommand message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
bool
champ_msgs__msg__GuardedCommand__copy(
  const champ_msgs__msg__GuardedCommand * input,
  champ_msgs__msg__GuardedCommand * output);

/// Initialize array of msg/GuardedCommand messages.
/**
 * It allocates the memory for the number of elements and calls
 * champ_msgs__msg__GuardedCommand__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
bool
champ_msgs__msg__GuardedCommand__Sequence__init(champ_msgs__msg__GuardedCommand__Sequence * array, size_t size);

/// Finalize array of msg/GuardedCommand messages.
/**
 * It calls
 * champ_msgs__msg__GuardedCommand__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
void
champ_msgs__msg__GuardedCommand__Sequence__fini(champ_msgs__msg__GuardedCommand__Sequence * array);

/// Create array of msg/GuardedCommand messages.
/**
 * It allocates the memory for the array and calls
 * champ_msgs__msg__GuardedCommand__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
champ_msgs__msg__GuardedCommand__Sequence *
champ_msgs__msg__GuardedCommand__Sequence__create(size_t size);

/// Destroy array of msg/GuardedCommand messages.
/**
 * It calls
 * champ_msgs__msg__GuardedCommand__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
void
champ_msgs__msg__GuardedCommand__Sequence__destroy(champ_msgs__msg__GuardedCommand__Sequence * array);

/// Check for msg/GuardedCommand message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
bool
champ_msgs__msg__GuardedCommand__Sequence__are_equal(const champ_msgs__msg__GuardedCommand__Sequence * lhs, const champ_msgs__msg__GuardedCommand__Sequence * rhs);

/// Copy an array of msg/GuardedCommand messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_champ_msgs
bool
champ_msgs__msg__GuardedCommand__Sequence__copy(
  const champ_msgs__msg__GuardedCommand__Sequence * input,
  champ_msgs__msg__GuardedCommand__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // CHAMP_MSGS__MSG__DETAIL__GUARDED_COMMAND__FUNCTIONS_H_
