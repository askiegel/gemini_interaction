// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from mini_pupper_interfaces:msg/Command.idl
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
#include "mini_pupper_interfaces/msg/detail/command__struct.h"
#include "mini_pupper_interfaces/msg/detail/command__functions.h"

#include "rosidl_runtime_c/primitives_sequence.h"
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool mini_pupper_interfaces__msg__matrix3x4__convert_from_py(PyObject * _pymsg, void * _ros_message);
PyObject * mini_pupper_interfaces__msg__matrix3x4__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool mini_pupper_interfaces__msg__command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[44];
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
    assert(strncmp("mini_pupper_interfaces.msg._command.Command", full_classname_dest, 43) == 0);
  }
  mini_pupper_interfaces__msg__Command * ros_message = _ros_message;
  {  // horizontal_velocity
    PyObject * field = PyObject_GetAttrString(_pymsg, "horizontal_velocity");
    if (!field) {
      return false;
    }
    {
      // TODO(dirk-thomas) use a better way to check the type before casting
      assert(field->ob_type != NULL);
      assert(field->ob_type->tp_name != NULL);
      assert(strcmp(field->ob_type->tp_name, "numpy.ndarray") == 0);
      PyArrayObject * seq_field = (PyArrayObject *)field;
      Py_INCREF(seq_field);
      assert(PyArray_NDIM(seq_field) == 1);
      assert(PyArray_TYPE(seq_field) == NPY_FLOAT64);
      Py_ssize_t size = 2;
      double * dest = ros_message->horizontal_velocity;
      for (Py_ssize_t i = 0; i < size; ++i) {
        double tmp = *(npy_float64 *)PyArray_GETPTR1(seq_field, i);
        memcpy(&dest[i], &tmp, sizeof(double));
      }
      Py_DECREF(seq_field);
    }
    Py_DECREF(field);
  }
  {  // yaw_rate
    PyObject * field = PyObject_GetAttrString(_pymsg, "yaw_rate");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->yaw_rate = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // height
    PyObject * field = PyObject_GetAttrString(_pymsg, "height");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->height = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // pitch
    PyObject * field = PyObject_GetAttrString(_pymsg, "pitch");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->pitch = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // roll
    PyObject * field = PyObject_GetAttrString(_pymsg, "roll");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->roll = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // yaw
    PyObject * field = PyObject_GetAttrString(_pymsg, "yaw");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->yaw = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // activation
    PyObject * field = PyObject_GetAttrString(_pymsg, "activation");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->activation = (int32_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // legs_location
    PyObject * field = PyObject_GetAttrString(_pymsg, "legs_location");
    if (!field) {
      return false;
    }
    if (!mini_pupper_interfaces__msg__matrix3x4__convert_from_py(field, &ros_message->legs_location)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // hop_event
    PyObject * field = PyObject_GetAttrString(_pymsg, "hop_event");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->hop_event = (Py_True == field);
    Py_DECREF(field);
  }
  {  // trot_event
    PyObject * field = PyObject_GetAttrString(_pymsg, "trot_event");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->trot_event = (Py_True == field);
    Py_DECREF(field);
  }
  {  // activate_event
    PyObject * field = PyObject_GetAttrString(_pymsg, "activate_event");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->activate_event = (Py_True == field);
    Py_DECREF(field);
  }
  {  // dance_activate_event
    PyObject * field = PyObject_GetAttrString(_pymsg, "dance_activate_event");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->dance_activate_event = (Py_True == field);
    Py_DECREF(field);
  }
  {  // pseudo_dance_event
    PyObject * field = PyObject_GetAttrString(_pymsg, "pseudo_dance_event");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->pseudo_dance_event = (Py_True == field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * mini_pupper_interfaces__msg__command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of Command */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("mini_pupper_interfaces.msg._command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "Command");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  mini_pupper_interfaces__msg__Command * ros_message = (mini_pupper_interfaces__msg__Command *)raw_ros_message;
  {  // horizontal_velocity
    PyObject * field = NULL;
    field = PyObject_GetAttrString(_pymessage, "horizontal_velocity");
    if (!field) {
      return NULL;
    }
    assert(field->ob_type != NULL);
    assert(field->ob_type->tp_name != NULL);
    assert(strcmp(field->ob_type->tp_name, "numpy.ndarray") == 0);
    PyArrayObject * seq_field = (PyArrayObject *)field;
    assert(PyArray_NDIM(seq_field) == 1);
    assert(PyArray_TYPE(seq_field) == NPY_FLOAT64);
    assert(sizeof(npy_float64) == sizeof(double));
    npy_float64 * dst = (npy_float64 *)PyArray_GETPTR1(seq_field, 0);
    double * src = &(ros_message->horizontal_velocity[0]);
    memcpy(dst, src, 2 * sizeof(double));
    Py_DECREF(field);
  }
  {  // yaw_rate
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->yaw_rate);
    {
      int rc = PyObject_SetAttrString(_pymessage, "yaw_rate", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // height
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->height);
    {
      int rc = PyObject_SetAttrString(_pymessage, "height", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // pitch
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->pitch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "pitch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // roll
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->roll);
    {
      int rc = PyObject_SetAttrString(_pymessage, "roll", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // yaw
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->yaw);
    {
      int rc = PyObject_SetAttrString(_pymessage, "yaw", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // activation
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->activation);
    {
      int rc = PyObject_SetAttrString(_pymessage, "activation", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // legs_location
    PyObject * field = NULL;
    field = mini_pupper_interfaces__msg__matrix3x4__convert_to_py(&ros_message->legs_location);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "legs_location", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // hop_event
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->hop_event ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "hop_event", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // trot_event
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->trot_event ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "trot_event", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // activate_event
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->activate_event ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "activate_event", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // dance_activate_event
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->dance_activate_event ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "dance_activate_event", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // pseudo_dance_event
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->pseudo_dance_event ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "pseudo_dance_event", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
