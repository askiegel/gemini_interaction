# generated from rosidl_generator_py/resource/_idl.py.em
# with input from mini_pupper_interfaces:msg/Command.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

# Member 'horizontal_velocity'
import numpy  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_Command(type):
    """Metaclass of message 'Command'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('mini_pupper_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'mini_pupper_interfaces.msg.Command')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__command
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__command
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__command
            cls._TYPE_SUPPORT = module.type_support_msg__msg__command
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__command

            from mini_pupper_interfaces.msg import Matrix3x4
            if Matrix3x4.__class__._TYPE_SUPPORT is None:
                Matrix3x4.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class Command(metaclass=Metaclass_Command):
    """Message class 'Command'."""

    __slots__ = [
        '_horizontal_velocity',
        '_yaw_rate',
        '_height',
        '_pitch',
        '_roll',
        '_yaw',
        '_activation',
        '_legs_location',
        '_hop_event',
        '_trot_event',
        '_activate_event',
        '_dance_activate_event',
        '_pseudo_dance_event',
    ]

    _fields_and_field_types = {
        'horizontal_velocity': 'double[2]',
        'yaw_rate': 'double',
        'height': 'double',
        'pitch': 'double',
        'roll': 'double',
        'yaw': 'double',
        'activation': 'int32',
        'legs_location': 'mini_pupper_interfaces/Matrix3x4',
        'hop_event': 'boolean',
        'trot_event': 'boolean',
        'activate_event': 'boolean',
        'dance_activate_event': 'boolean',
        'pseudo_dance_event': 'boolean',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.Array(rosidl_parser.definition.BasicType('double'), 2),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['mini_pupper_interfaces', 'msg'], 'Matrix3x4'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        if 'horizontal_velocity' not in kwargs:
            self.horizontal_velocity = numpy.zeros(2, dtype=numpy.float64)
        else:
            self.horizontal_velocity = kwargs.get('horizontal_velocity')
        self.yaw_rate = kwargs.get('yaw_rate', float())
        self.height = kwargs.get('height', float())
        self.pitch = kwargs.get('pitch', float())
        self.roll = kwargs.get('roll', float())
        self.yaw = kwargs.get('yaw', float())
        self.activation = kwargs.get('activation', int())
        from mini_pupper_interfaces.msg import Matrix3x4
        self.legs_location = kwargs.get('legs_location', Matrix3x4())
        self.hop_event = kwargs.get('hop_event', bool())
        self.trot_event = kwargs.get('trot_event', bool())
        self.activate_event = kwargs.get('activate_event', bool())
        self.dance_activate_event = kwargs.get('dance_activate_event', bool())
        self.pseudo_dance_event = kwargs.get('pseudo_dance_event', bool())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if any(self.horizontal_velocity != other.horizontal_velocity):
            return False
        if self.yaw_rate != other.yaw_rate:
            return False
        if self.height != other.height:
            return False
        if self.pitch != other.pitch:
            return False
        if self.roll != other.roll:
            return False
        if self.yaw != other.yaw:
            return False
        if self.activation != other.activation:
            return False
        if self.legs_location != other.legs_location:
            return False
        if self.hop_event != other.hop_event:
            return False
        if self.trot_event != other.trot_event:
            return False
        if self.activate_event != other.activate_event:
            return False
        if self.dance_activate_event != other.dance_activate_event:
            return False
        if self.pseudo_dance_event != other.pseudo_dance_event:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def horizontal_velocity(self):
        """Message field 'horizontal_velocity'."""
        return self._horizontal_velocity

    @horizontal_velocity.setter
    def horizontal_velocity(self, value):
        if isinstance(value, numpy.ndarray):
            assert value.dtype == numpy.float64, \
                "The 'horizontal_velocity' numpy.ndarray() must have the dtype of 'numpy.float64'"
            assert value.size == 2, \
                "The 'horizontal_velocity' numpy.ndarray() must have a size of 2"
            self._horizontal_velocity = value
            return
        if __debug__:
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 len(value) == 2 and
                 all(isinstance(v, float) for v in value) and
                 all(not (val < -1.7976931348623157e+308 or val > 1.7976931348623157e+308) or math.isinf(val) for val in value)), \
                "The 'horizontal_velocity' field must be a set or sequence with length 2 and each value of type 'float' and each double in [-179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000, 179769313486231570814527423731704356798070567525844996598917476803157260780028538760589558632766878171540458953514382464234321326889464182768467546703537516986049910576551282076245490090389328944075868508455133942304583236903222948165808559332123348274797826204144723168738177180919299881250404026184124858368.000000]"
        self._horizontal_velocity = numpy.array(value, dtype=numpy.float64)

    @builtins.property
    def yaw_rate(self):
        """Message field 'yaw_rate'."""
        return self._yaw_rate

    @yaw_rate.setter
    def yaw_rate(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'yaw_rate' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'yaw_rate' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._yaw_rate = value

    @builtins.property
    def height(self):
        """Message field 'height'."""
        return self._height

    @height.setter
    def height(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'height' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'height' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._height = value

    @builtins.property
    def pitch(self):
        """Message field 'pitch'."""
        return self._pitch

    @pitch.setter
    def pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'pitch' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'pitch' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._pitch = value

    @builtins.property
    def roll(self):
        """Message field 'roll'."""
        return self._roll

    @roll.setter
    def roll(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'roll' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'roll' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._roll = value

    @builtins.property
    def yaw(self):
        """Message field 'yaw'."""
        return self._yaw

    @yaw.setter
    def yaw(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'yaw' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'yaw' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._yaw = value

    @builtins.property
    def activation(self):
        """Message field 'activation'."""
        return self._activation

    @activation.setter
    def activation(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'activation' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'activation' field must be an integer in [-2147483648, 2147483647]"
        self._activation = value

    @builtins.property
    def legs_location(self):
        """Message field 'legs_location'."""
        return self._legs_location

    @legs_location.setter
    def legs_location(self, value):
        if __debug__:
            from mini_pupper_interfaces.msg import Matrix3x4
            assert \
                isinstance(value, Matrix3x4), \
                "The 'legs_location' field must be a sub message of type 'Matrix3x4'"
        self._legs_location = value

    @builtins.property
    def hop_event(self):
        """Message field 'hop_event'."""
        return self._hop_event

    @hop_event.setter
    def hop_event(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'hop_event' field must be of type 'bool'"
        self._hop_event = value

    @builtins.property
    def trot_event(self):
        """Message field 'trot_event'."""
        return self._trot_event

    @trot_event.setter
    def trot_event(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'trot_event' field must be of type 'bool'"
        self._trot_event = value

    @builtins.property
    def activate_event(self):
        """Message field 'activate_event'."""
        return self._activate_event

    @activate_event.setter
    def activate_event(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'activate_event' field must be of type 'bool'"
        self._activate_event = value

    @builtins.property
    def dance_activate_event(self):
        """Message field 'dance_activate_event'."""
        return self._dance_activate_event

    @dance_activate_event.setter
    def dance_activate_event(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'dance_activate_event' field must be of type 'bool'"
        self._dance_activate_event = value

    @builtins.property
    def pseudo_dance_event(self):
        """Message field 'pseudo_dance_event'."""
        return self._pseudo_dance_event

    @pseudo_dance_event.setter
    def pseudo_dance_event(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'pseudo_dance_event' field must be of type 'bool'"
        self._pseudo_dance_event = value
