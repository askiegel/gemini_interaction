// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from champ_msgs:msg/GuardedCommandStatus.idl
// generated code does not contain a copyright notice
#include "champ_msgs/msg/detail/guarded_command_status__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `controller_session`
// Member `host_boot_id`
// Member `bridge_epoch`
// Member `reason`
#include "rosidl_runtime_c/string_functions.h"
// Member `velocity`
#include "geometry_msgs/msg/detail/twist__functions.h"

bool
champ_msgs__msg__GuardedCommandStatus__init(champ_msgs__msg__GuardedCommandStatus * msg)
{
  if (!msg) {
    return false;
  }
  // protocol_version
  // controller_session
  if (!rosidl_runtime_c__String__init(&msg->controller_session)) {
    champ_msgs__msg__GuardedCommandStatus__fini(msg);
    return false;
  }
  // host_boot_id
  if (!rosidl_runtime_c__String__init(&msg->host_boot_id)) {
    champ_msgs__msg__GuardedCommandStatus__fini(msg);
    return false;
  }
  // bridge_epoch
  if (!rosidl_runtime_c__String__init(&msg->bridge_epoch)) {
    champ_msgs__msg__GuardedCommandStatus__fini(msg);
    return false;
  }
  // evaluated_ns
  // generation
  // sequence
  // synchronized
  // active
  // gait_zero
  // deadline_ns
  // reason
  if (!rosidl_runtime_c__String__init(&msg->reason)) {
    champ_msgs__msg__GuardedCommandStatus__fini(msg);
    return false;
  }
  // last_operation
  // last_request_generation
  // last_request_sequence
  // last_request_issued_ns
  // last_request_accepted
  // velocity
  if (!geometry_msgs__msg__Twist__init(&msg->velocity)) {
    champ_msgs__msg__GuardedCommandStatus__fini(msg);
    return false;
  }
  // guided_handoff_supported
  return true;
}

void
champ_msgs__msg__GuardedCommandStatus__fini(champ_msgs__msg__GuardedCommandStatus * msg)
{
  if (!msg) {
    return;
  }
  // protocol_version
  // controller_session
  rosidl_runtime_c__String__fini(&msg->controller_session);
  // host_boot_id
  rosidl_runtime_c__String__fini(&msg->host_boot_id);
  // bridge_epoch
  rosidl_runtime_c__String__fini(&msg->bridge_epoch);
  // evaluated_ns
  // generation
  // sequence
  // synchronized
  // active
  // gait_zero
  // deadline_ns
  // reason
  rosidl_runtime_c__String__fini(&msg->reason);
  // last_operation
  // last_request_generation
  // last_request_sequence
  // last_request_issued_ns
  // last_request_accepted
  // velocity
  geometry_msgs__msg__Twist__fini(&msg->velocity);
  // guided_handoff_supported
}

bool
champ_msgs__msg__GuardedCommandStatus__are_equal(const champ_msgs__msg__GuardedCommandStatus * lhs, const champ_msgs__msg__GuardedCommandStatus * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // protocol_version
  if (lhs->protocol_version != rhs->protocol_version) {
    return false;
  }
  // controller_session
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->controller_session), &(rhs->controller_session)))
  {
    return false;
  }
  // host_boot_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->host_boot_id), &(rhs->host_boot_id)))
  {
    return false;
  }
  // bridge_epoch
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->bridge_epoch), &(rhs->bridge_epoch)))
  {
    return false;
  }
  // evaluated_ns
  if (lhs->evaluated_ns != rhs->evaluated_ns) {
    return false;
  }
  // generation
  if (lhs->generation != rhs->generation) {
    return false;
  }
  // sequence
  if (lhs->sequence != rhs->sequence) {
    return false;
  }
  // synchronized
  if (lhs->synchronized != rhs->synchronized) {
    return false;
  }
  // active
  if (lhs->active != rhs->active) {
    return false;
  }
  // gait_zero
  if (lhs->gait_zero != rhs->gait_zero) {
    return false;
  }
  // deadline_ns
  if (lhs->deadline_ns != rhs->deadline_ns) {
    return false;
  }
  // reason
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->reason), &(rhs->reason)))
  {
    return false;
  }
  // last_operation
  if (lhs->last_operation != rhs->last_operation) {
    return false;
  }
  // last_request_generation
  if (lhs->last_request_generation != rhs->last_request_generation) {
    return false;
  }
  // last_request_sequence
  if (lhs->last_request_sequence != rhs->last_request_sequence) {
    return false;
  }
  // last_request_issued_ns
  if (lhs->last_request_issued_ns != rhs->last_request_issued_ns) {
    return false;
  }
  // last_request_accepted
  if (lhs->last_request_accepted != rhs->last_request_accepted) {
    return false;
  }
  // velocity
  if (!geometry_msgs__msg__Twist__are_equal(
      &(lhs->velocity), &(rhs->velocity)))
  {
    return false;
  }
  // guided_handoff_supported
  if (lhs->guided_handoff_supported != rhs->guided_handoff_supported) {
    return false;
  }
  return true;
}

bool
champ_msgs__msg__GuardedCommandStatus__copy(
  const champ_msgs__msg__GuardedCommandStatus * input,
  champ_msgs__msg__GuardedCommandStatus * output)
{
  if (!input || !output) {
    return false;
  }
  // protocol_version
  output->protocol_version = input->protocol_version;
  // controller_session
  if (!rosidl_runtime_c__String__copy(
      &(input->controller_session), &(output->controller_session)))
  {
    return false;
  }
  // host_boot_id
  if (!rosidl_runtime_c__String__copy(
      &(input->host_boot_id), &(output->host_boot_id)))
  {
    return false;
  }
  // bridge_epoch
  if (!rosidl_runtime_c__String__copy(
      &(input->bridge_epoch), &(output->bridge_epoch)))
  {
    return false;
  }
  // evaluated_ns
  output->evaluated_ns = input->evaluated_ns;
  // generation
  output->generation = input->generation;
  // sequence
  output->sequence = input->sequence;
  // synchronized
  output->synchronized = input->synchronized;
  // active
  output->active = input->active;
  // gait_zero
  output->gait_zero = input->gait_zero;
  // deadline_ns
  output->deadline_ns = input->deadline_ns;
  // reason
  if (!rosidl_runtime_c__String__copy(
      &(input->reason), &(output->reason)))
  {
    return false;
  }
  // last_operation
  output->last_operation = input->last_operation;
  // last_request_generation
  output->last_request_generation = input->last_request_generation;
  // last_request_sequence
  output->last_request_sequence = input->last_request_sequence;
  // last_request_issued_ns
  output->last_request_issued_ns = input->last_request_issued_ns;
  // last_request_accepted
  output->last_request_accepted = input->last_request_accepted;
  // velocity
  if (!geometry_msgs__msg__Twist__copy(
      &(input->velocity), &(output->velocity)))
  {
    return false;
  }
  // guided_handoff_supported
  output->guided_handoff_supported = input->guided_handoff_supported;
  return true;
}

champ_msgs__msg__GuardedCommandStatus *
champ_msgs__msg__GuardedCommandStatus__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  champ_msgs__msg__GuardedCommandStatus * msg = (champ_msgs__msg__GuardedCommandStatus *)allocator.allocate(sizeof(champ_msgs__msg__GuardedCommandStatus), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(champ_msgs__msg__GuardedCommandStatus));
  bool success = champ_msgs__msg__GuardedCommandStatus__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
champ_msgs__msg__GuardedCommandStatus__destroy(champ_msgs__msg__GuardedCommandStatus * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    champ_msgs__msg__GuardedCommandStatus__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
champ_msgs__msg__GuardedCommandStatus__Sequence__init(champ_msgs__msg__GuardedCommandStatus__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  champ_msgs__msg__GuardedCommandStatus * data = NULL;

  if (size) {
    data = (champ_msgs__msg__GuardedCommandStatus *)allocator.zero_allocate(size, sizeof(champ_msgs__msg__GuardedCommandStatus), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = champ_msgs__msg__GuardedCommandStatus__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        champ_msgs__msg__GuardedCommandStatus__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
champ_msgs__msg__GuardedCommandStatus__Sequence__fini(champ_msgs__msg__GuardedCommandStatus__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      champ_msgs__msg__GuardedCommandStatus__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

champ_msgs__msg__GuardedCommandStatus__Sequence *
champ_msgs__msg__GuardedCommandStatus__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  champ_msgs__msg__GuardedCommandStatus__Sequence * array = (champ_msgs__msg__GuardedCommandStatus__Sequence *)allocator.allocate(sizeof(champ_msgs__msg__GuardedCommandStatus__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = champ_msgs__msg__GuardedCommandStatus__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
champ_msgs__msg__GuardedCommandStatus__Sequence__destroy(champ_msgs__msg__GuardedCommandStatus__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    champ_msgs__msg__GuardedCommandStatus__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
champ_msgs__msg__GuardedCommandStatus__Sequence__are_equal(const champ_msgs__msg__GuardedCommandStatus__Sequence * lhs, const champ_msgs__msg__GuardedCommandStatus__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!champ_msgs__msg__GuardedCommandStatus__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
champ_msgs__msg__GuardedCommandStatus__Sequence__copy(
  const champ_msgs__msg__GuardedCommandStatus__Sequence * input,
  champ_msgs__msg__GuardedCommandStatus__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(champ_msgs__msg__GuardedCommandStatus);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    champ_msgs__msg__GuardedCommandStatus * data =
      (champ_msgs__msg__GuardedCommandStatus *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!champ_msgs__msg__GuardedCommandStatus__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          champ_msgs__msg__GuardedCommandStatus__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!champ_msgs__msg__GuardedCommandStatus__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
