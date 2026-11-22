# generated from rosidl_generator_py/resource/_idl.py.em
# with input from mini_pupper_interfaces:msg/Tracking.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_Tracking(type):
    """Metaclass of message 'Tracking'."""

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
                'mini_pupper_interfaces.msg.Tracking')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__tracking
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__tracking
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__tracking
            cls._TYPE_SUPPORT = module.type_support_msg__msg__tracking
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__tracking

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class Tracking(metaclass=Metaclass_Tracking):
    """Message class 'Tracking'."""

    __slots__ = [
        '_confidence',
        '_center_x',
        '_top_y',
        '_bounding_area',
        '_track_id',
    ]

    _fields_and_field_types = {
        'confidence': 'float',
        'center_x': 'float',
        'top_y': 'float',
        'bounding_area': 'float',
        'track_id': 'string',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.confidence = kwargs.get('confidence', float())
        self.center_x = kwargs.get('center_x', float())
        self.top_y = kwargs.get('top_y', float())
        self.bounding_area = kwargs.get('bounding_area', float())
        self.track_id = kwargs.get('track_id', str())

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
        if self.confidence != other.confidence:
            return False
        if self.center_x != other.center_x:
            return False
        if self.top_y != other.top_y:
            return False
        if self.bounding_area != other.bounding_area:
            return False
        if self.track_id != other.track_id:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def confidence(self):
        """Message field 'confidence'."""
        return self._confidence

    @confidence.setter
    def confidence(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'confidence' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'confidence' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._confidence = value

    @builtins.property
    def center_x(self):
        """Message field 'center_x'."""
        return self._center_x

    @center_x.setter
    def center_x(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'center_x' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'center_x' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._center_x = value

    @builtins.property
    def top_y(self):
        """Message field 'top_y'."""
        return self._top_y

    @top_y.setter
    def top_y(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'top_y' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'top_y' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._top_y = value

    @builtins.property
    def bounding_area(self):
        """Message field 'bounding_area'."""
        return self._bounding_area

    @bounding_area.setter
    def bounding_area(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'bounding_area' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'bounding_area' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._bounding_area = value

    @builtins.property
    def track_id(self):
        """Message field 'track_id'."""
        return self._track_id

    @track_id.setter
    def track_id(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'track_id' field must be of type 'str'"
        self._track_id = value
