// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from champ_msgs:msg/GuardedCommand.idl
// generated code does not contain a copyright notice
#include "champ_msgs/msg/detail/guarded_command__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `controller_session`
// Member `host_boot_id`
// Member `bridge_epoch`
// Member `guidance_scope`
// Member `producer_session`
#include "rosidl_runtime_c/string_functions.h"
// Member `velocity`
#include "geometry_msgs/msg/detail/twist__functions.h"

bool
champ_msgs__msg__GuardedCommand__init(champ_msgs__msg__GuardedCommand * msg)
{
  if (!msg) {
    return false;
  }
  // operation
  // controller_session
  if (!rosidl_runtime_c__String__init(&msg->controller_session)) {
    champ_msgs__msg__GuardedCommand__fini(msg);
    return false;
  }
  // host_boot_id
  if (!rosidl_runtime_c__String__init(&msg->host_boot_id)) {
    champ_msgs__msg__GuardedCommand__fini(msg);
    return false;
  }
  // bridge_epoch
  if (!rosidl_runtime_c__String__init(&msg->bridge_epoch)) {
    champ_msgs__msg__GuardedCommand__fini(msg);
    return false;
  }
  // generation
  // sequence
  // issued_ns
  // start_ns
  // deadline_ns
  // velocity
  if (!geometry_msgs__msg__Twist__init(&msg->velocity)) {
    champ_msgs__msg__GuardedCommand__fini(msg);
    return false;
  }
  // previous_generation
  // source_stamp_ns
  // guidance_scope
  if (!rosidl_runtime_c__String__init(&msg->guidance_scope)) {
    champ_msgs__msg__GuardedCommand__fini(msg);
    return false;
  }
  // producer_session
  if (!rosidl_runtime_c__String__init(&msg->producer_session)) {
    champ_msgs__msg__GuardedCommand__fini(msg);
    return false;
  }
  return true;
}

void
champ_msgs__msg__GuardedCommand__fini(champ_msgs__msg__GuardedCommand * msg)
{
  if (!msg) {
    return;
  }
  // operation
  // controller_session
  rosidl_runtime_c__String__fini(&msg->controller_session);
  // host_boot_id
  rosidl_runtime_c__String__fini(&msg->host_boot_id);
  // bridge_epoch
  rosidl_runtime_c__String__fini(&msg->bridge_epoch);
  // generation
  // sequence
  // issued_ns
  // start_ns
  // deadline_ns
  // velocity
  geometry_msgs__msg__Twist__fini(&msg->velocity);
  // previous_generation
  // source_stamp_ns
  // guidance_scope
  rosidl_runtime_c__String__fini(&msg->guidance_scope);
  // producer_session
  rosidl_runtime_c__String__fini(&msg->producer_session);
}

bool
champ_msgs__msg__GuardedCommand__are_equal(const champ_msgs__msg__GuardedCommand * lhs, const champ_msgs__msg__GuardedCommand * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // operation
  if (lhs->operation != rhs->operation) {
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
  // generation
  if (lhs->generation != rhs->generation) {
    return false;
  }
  // sequence
  if (lhs->sequence != rhs->sequence) {
    return false;
  }
  // issued_ns
  if (lhs->issued_ns != rhs->issued_ns) {
    return false;
  }
  // start_ns
  if (lhs->start_ns != rhs->start_ns) {
    return false;
  }
  // deadline_ns
  if (lhs->deadline_ns != rhs->deadline_ns) {
    return false;
  }
  // velocity
  if (!geometry_msgs__msg__Twist__are_equal(
      &(lhs->velocity), &(rhs->velocity)))
  {
    return false;
  }
  // previous_generation
  if (lhs->previous_generation != rhs->previous_generation) {
    return false;
  }
  // source_stamp_ns
  if (lhs->source_stamp_ns != rhs->source_stamp_ns) {
    return false;
  }
  // guidance_scope
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->guidance_scope), &(rhs->guidance_scope)))
  {
    return false;
  }
  // producer_session
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->producer_session), &(rhs->producer_session)))
  {
    return false;
  }
  return true;
}

bool
champ_msgs__msg__GuardedCommand__copy(
  const champ_msgs__msg__GuardedCommand * input,
  champ_msgs__msg__GuardedCommand * output)
{
  if (!input || !output) {
    return false;
  }
  // operation
  output->operation = input->operation;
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
  // generation
  output->generation = input->generation;
  // sequence
  output->sequence = input->sequence;
  // issued_ns
  output->issued_ns = input->issued_ns;
  // start_ns
  output->start_ns = input->start_ns;
  // deadline_ns
  output->deadline_ns = input->deadline_ns;
  // velocity
  if (!geometry_msgs__msg__Twist__copy(
      &(input->velocity), &(output->velocity)))
  {
    return false;
  }
  // previous_generation
  output->previous_generation = input->previous_generation;
  // source_stamp_ns
  output->source_stamp_ns = input->source_stamp_ns;
  // guidance_scope
  if (!rosidl_runtime_c__String__copy(
      &(input->guidance_scope), &(output->guidance_scope)))
  {
    return false;
  }
  // producer_session
  if (!rosidl_runtime_c__String__copy(
      &(input->producer_session), &(output->producer_session)))
  {
    return false;
  }
  return true;
}

champ_msgs__msg__GuardedCommand *
champ_msgs__msg__GuardedCommand__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  champ_msgs__msg__GuardedCommand * msg = (champ_msgs__msg__GuardedCommand *)allocator.allocate(sizeof(champ_msgs__msg__GuardedCommand), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(champ_msgs__msg__GuardedCommand));
  bool success = champ_msgs__msg__GuardedCommand__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
champ_msgs__msg__GuardedCommand__destroy(champ_msgs__msg__GuardedCommand * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    champ_msgs__msg__GuardedCommand__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
champ_msgs__msg__GuardedCommand__Sequence__init(champ_msgs__msg__GuardedCommand__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  champ_msgs__msg__GuardedCommand * data = NULL;

  if (size) {
    data = (champ_msgs__msg__GuardedCommand *)allocator.zero_allocate(size, sizeof(champ_msgs__msg__GuardedCommand), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = champ_msgs__msg__GuardedCommand__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        champ_msgs__msg__GuardedCommand__fini(&data[i - 1]);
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
champ_msgs__msg__GuardedCommand__Sequence__fini(champ_msgs__msg__GuardedCommand__Sequence * array)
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
      champ_msgs__msg__GuardedCommand__fini(&array->data[i]);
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

champ_msgs__msg__GuardedCommand__Sequence *
champ_msgs__msg__GuardedCommand__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  champ_msgs__msg__GuardedCommand__Sequence * array = (champ_msgs__msg__GuardedCommand__Sequence *)allocator.allocate(sizeof(champ_msgs__msg__GuardedCommand__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = champ_msgs__msg__GuardedCommand__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
champ_msgs__msg__GuardedCommand__Sequence__destroy(champ_msgs__msg__GuardedCommand__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    champ_msgs__msg__GuardedCommand__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
champ_msgs__msg__GuardedCommand__Sequence__are_equal(const champ_msgs__msg__GuardedCommand__Sequence * lhs, const champ_msgs__msg__GuardedCommand__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!champ_msgs__msg__GuardedCommand__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
champ_msgs__msg__GuardedCommand__Sequence__copy(
  const champ_msgs__msg__GuardedCommand__Sequence * input,
  champ_msgs__msg__GuardedCommand__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(champ_msgs__msg__GuardedCommand);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    champ_msgs__msg__GuardedCommand * data =
      (champ_msgs__msg__GuardedCommand *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!champ_msgs__msg__GuardedCommand__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          champ_msgs__msg__GuardedCommand__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!champ_msgs__msg__GuardedCommand__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
