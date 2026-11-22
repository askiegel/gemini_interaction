// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from champ_msgs:msg/GuardedCommand.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "champ_msgs/msg/detail/guarded_command__struct.h"
#include "champ_msgs/msg/detail/guarded_command__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool geometry_msgs__msg__twist__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * geometry_msgs__msg__twist__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool champ_msgs__msg__guarded_command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[47];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("champ_msgs.msg._guarded_command.GuardedCommand", full_classname_dest, 46) == 0);
  }
  champ_msgs__msg__GuardedCommand * ros_message = _ros_message;
  {  // operation
    PyObject * field = PyObject_GetAttrString(_pymsg, "operation");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->operation = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // controller_session
    PyObject * field = PyObject_GetAttrString(_pymsg, "controller_session");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->controller_session, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // host_boot_id
    PyObject * field = PyObject_GetAttrString(_pymsg, "host_boot_id");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->host_boot_id, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // bridge_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "bridge_epoch");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->bridge_epoch, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // generation
    PyObject * field = PyObject_GetAttrString(_pymsg, "generation");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->generation = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // sequence
    PyObject * field = PyObject_GetAttrString(_pymsg, "sequence");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sequence = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // issued_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "issued_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->issued_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // start_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "start_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->start_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // deadline_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "deadline_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->deadline_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // velocity
    PyObject * field = PyObject_GetAttrString(_pymsg, "velocity");
    if (!field) {
      return false;
    }
    if (!geometry_msgs__msg__twist__convert_from_py(field, &ros_message->velocity)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // previous_generation
    PyObject * field = PyObject_GetAttrString(_pymsg, "previous_generation");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->previous_generation = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // source_stamp_ns
    PyObject * field = PyObject_GetAttrString(_pymsg, "source_stamp_ns");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->source_stamp_ns = PyLong_AsLongLong(field);
    Py_DECREF(field);
  }
  {  // guidance_scope
    PyObject * field = PyObject_GetAttrString(_pymsg, "guidance_scope");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->guidance_scope, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // producer_session
    PyObject * field = PyObject_GetAttrString(_pymsg, "producer_session");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->producer_session, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * champ_msgs__msg__guarded_command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of GuardedCommand */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("champ_msgs.msg._guarded_command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "GuardedCommand");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  champ_msgs__msg__GuardedCommand * ros_message = (champ_msgs__msg__GuardedCommand *)raw_ros_message;
  {  // operation
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->operation);
    {
      int rc = PyObject_SetAttrString(_pymessage, "operation", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // controller_session
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->controller_session.data,
      strlen(ros_message->controller_session.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "controller_session", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // host_boot_id
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->host_boot_id.data,
      strlen(ros_message->host_boot_id.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "host_boot_id", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // bridge_epoch
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->bridge_epoch.data,
      strlen(ros_message->bridge_epoch.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "bridge_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // generation
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->generation);
    {
      int rc = PyObject_SetAttrString(_pymessage, "generation", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sequence
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->sequence);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sequence", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // issued_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->issued_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "issued_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // start_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->start_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "start_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // deadline_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->deadline_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "deadline_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // velocity
    PyObject * field = NULL;
    field = geometry_msgs__msg__twist__convert_to_py(&ros_message->velocity);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "velocity", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // previous_generation
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->previous_generation);
    {
      int rc = PyObject_SetAttrString(_pymessage, "previous_generation", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source_stamp_ns
    PyObject * field = NULL;
    field = PyLong_FromLongLong(ros_message->source_stamp_ns);
    {
      int rc = PyObject_SetAttrString(_pymessage, "source_stamp_ns", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // guidance_scope
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->guidance_scope.data,
      strlen(ros_message->guidance_scope.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "guidance_scope", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // producer_session
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->producer_session.data,
      strlen(ros_message->producer_session.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "producer_session", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
