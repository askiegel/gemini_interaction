# generated from rosidl_generator_py/resource/_idl.py.em
# with input from champ_msgs:msg/GuardedCommand.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_GuardedCommand(type):
    """Metaclass of message 'GuardedCommand'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'SYNC': 0,
        'START': 1,
        'HEARTBEAT': 2,
        'STOP': 3,
        'EMERGENCY': 4,
        'GUIDED_HANDOFF': 5,
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('champ_msgs')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'champ_msgs.msg.GuardedCommand')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__guarded_command
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__guarded_command
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__guarded_command
            cls._TYPE_SUPPORT = module.type_support_msg__msg__guarded_command
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__guarded_command

            from geometry_msgs.msg import Twist
            if Twist.__class__._TYPE_SUPPORT is None:
                Twist.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'SYNC': cls.__constants['SYNC'],
            'START': cls.__constants['START'],
            'HEARTBEAT': cls.__constants['HEARTBEAT'],
            'STOP': cls.__constants['STOP'],
            'EMERGENCY': cls.__constants['EMERGENCY'],
            'GUIDED_HANDOFF': cls.__constants['GUIDED_HANDOFF'],
        }

    @property
    def SYNC(self):
        """Message constant 'SYNC'."""
        return Metaclass_GuardedCommand.__constants['SYNC']

    @property
    def START(self):
        """Message constant 'START'."""
        return Metaclass_GuardedCommand.__constants['START']

    @property
    def HEARTBEAT(self):
        """Message constant 'HEARTBEAT'."""
        return Metaclass_GuardedCommand.__constants['HEARTBEAT']

    @property
    def STOP(self):
        """Message constant 'STOP'."""
        return Metaclass_GuardedCommand.__constants['STOP']

    @property
    def EMERGENCY(self):
        """Message constant 'EMERGENCY'."""
        return Metaclass_GuardedCommand.__constants['EMERGENCY']

    @property
    def GUIDED_HANDOFF(self):
        """Message constant 'GUIDED_HANDOFF'."""
        return Metaclass_GuardedCommand.__constants['GUIDED_HANDOFF']


class GuardedCommand(metaclass=Metaclass_GuardedCommand):
    """
    Message class 'GuardedCommand'.

    Constants:
      SYNC
      START
      HEARTBEAT
      STOP
      EMERGENCY
      GUIDED_HANDOFF
    """

    __slots__ = [
        '_operation',
        '_controller_session',
        '_host_boot_id',
        '_bridge_epoch',
        '_generation',
        '_sequence',
        '_issued_ns',
        '_start_ns',
        '_deadline_ns',
        '_velocity',
        '_previous_generation',
        '_source_stamp_ns',
        '_guidance_scope',
        '_producer_session',
    ]

    _fields_and_field_types = {
        'operation': 'uint8',
        'controller_session': 'string<64>',
        'host_boot_id': 'string<64>',
        'bridge_epoch': 'string<64>',
        'generation': 'uint64',
        'sequence': 'uint64',
        'issued_ns': 'int64',
        'start_ns': 'int64',
        'deadline_ns': 'int64',
        'velocity': 'geometry_msgs/Twist',
        'previous_generation': 'uint64',
        'source_stamp_ns': 'int64',
        'guidance_scope': 'string<64>',
        'producer_session': 'string<64>',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'Twist'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.operation = kwargs.get('operation', int())
        self.controller_session = kwargs.get('controller_session', str())
        self.host_boot_id = kwargs.get('host_boot_id', str())
        self.bridge_epoch = kwargs.get('bridge_epoch', str())
        self.generation = kwargs.get('generation', int())
        self.sequence = kwargs.get('sequence', int())
        self.issued_ns = kwargs.get('issued_ns', int())
        self.start_ns = kwargs.get('start_ns', int())
        self.deadline_ns = kwargs.get('deadline_ns', int())
        from geometry_msgs.msg import Twist
        self.velocity = kwargs.get('velocity', Twist())
        self.previous_generation = kwargs.get('previous_generation', int())
        self.source_stamp_ns = kwargs.get('source_stamp_ns', int())
        self.guidance_scope = kwargs.get('guidance_scope', str())
        self.producer_session = kwargs.get('producer_session', str())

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
        if self.operation != other.operation:
            return False
        if self.controller_session != other.controller_session:
            return False
        if self.host_boot_id != other.host_boot_id:
            return False
        if self.bridge_epoch != other.bridge_epoch:
            return False
        if self.generation != other.generation:
            return False
        if self.sequence != other.sequence:
            return False
        if self.issued_ns != other.issued_ns:
            return False
        if self.start_ns != other.start_ns:
            return False
        if self.deadline_ns != other.deadline_ns:
            return False
        if self.velocity != other.velocity:
            return False
        if self.previous_generation != other.previous_generation:
            return False
        if self.source_stamp_ns != other.source_stamp_ns:
            return False
        if self.guidance_scope != other.guidance_scope:
            return False
        if self.producer_session != other.producer_session:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def operation(self):
        """Message field 'operation'."""
        return self._operation

    @operation.setter
    def operation(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'operation' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'operation' field must be an unsigned integer in [0, 255]"
        self._operation = value

    @builtins.property
    def controller_session(self):
        """Message field 'controller_session'."""
        return self._controller_session

    @controller_session.setter
    def controller_session(self, value):
        if __debug__:
            from collections import UserString
            assert \
                (isinstance(value, (str, UserString)) and
                 len(value) <= 64), \
                "The 'controller_session' field must be string value " \
                'not longer than 64'
        self._controller_session = value

    @builtins.property
    def host_boot_id(self):
        """Message field 'host_boot_id'."""
        return self._host_boot_id

    @host_boot_id.setter
    def host_boot_id(self, value):
        if __debug__:
            from collections import UserString
            assert \
                (isinstance(value, (str, UserString)) and
                 len(value) <= 64), \
                "The 'host_boot_id' field must be string value " \
                'not longer than 64'
        self._host_boot_id = value

    @builtins.property
    def bridge_epoch(self):
        """Message field 'bridge_epoch'."""
        return self._bridge_epoch

    @bridge_epoch.setter
    def bridge_epoch(self, value):
        if __debug__:
            from collections import UserString
            assert \
                (isinstance(value, (str, UserString)) and
                 len(value) <= 64), \
                "The 'bridge_epoch' field must be string value " \
                'not longer than 64'
        self._bridge_epoch = value

    @builtins.property
    def generation(self):
        """Message field 'generation'."""
        return self._generation

    @generation.setter
    def generation(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'generation' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'generation' field must be an unsigned integer in [0, 18446744073709551615]"
        self._generation = value

    @builtins.property
    def sequence(self):
        """Message field 'sequence'."""
        return self._sequence

    @sequence.setter
    def sequence(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'sequence' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'sequence' field must be an unsigned integer in [0, 18446744073709551615]"
        self._sequence = value

    @builtins.property
    def issued_ns(self):
        """Message field 'issued_ns'."""
        return self._issued_ns

    @issued_ns.setter
    def issued_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'issued_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'issued_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._issued_ns = value

    @builtins.property
    def start_ns(self):
        """Message field 'start_ns'."""
        return self._start_ns

    @start_ns.setter
    def start_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'start_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'start_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._start_ns = value

    @builtins.property
    def deadline_ns(self):
        """Message field 'deadline_ns'."""
        return self._deadline_ns

    @deadline_ns.setter
    def deadline_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'deadline_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'deadline_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._deadline_ns = value

    @builtins.property
    def velocity(self):
        """Message field 'velocity'."""
        return self._velocity

    @velocity.setter
    def velocity(self, value):
        if __debug__:
            from geometry_msgs.msg import Twist
            assert \
                isinstance(value, Twist), \
                "The 'velocity' field must be a sub message of type 'Twist'"
        self._velocity = value

    @builtins.property
    def previous_generation(self):
        """Message field 'previous_generation'."""
        return self._previous_generation

    @previous_generation.setter
    def previous_generation(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'previous_generation' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'previous_generation' field must be an unsigned integer in [0, 18446744073709551615]"
        self._previous_generation = value

    @builtins.property
    def source_stamp_ns(self):
        """Message field 'source_stamp_ns'."""
        return self._source_stamp_ns

    @source_stamp_ns.setter
    def source_stamp_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'source_stamp_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'source_stamp_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._source_stamp_ns = value

    @builtins.property
    def guidance_scope(self):
        """Message field 'guidance_scope'."""
        return self._guidance_scope

    @guidance_scope.setter
    def guidance_scope(self, value):
        if __debug__:
            from collections import UserString
            assert \
                (isinstance(value, (str, UserString)) and
                 len(value) <= 64), \
                "The 'guidance_scope' field must be string value " \
                'not longer than 64'
        self._guidance_scope = value

    @builtins.property
    def producer_session(self):
        """Message field 'producer_session'."""
        return self._producer_session

    @producer_session.setter
    def producer_session(self, value):
        if __debug__:
            from collections import UserString
            assert \
                (isinstance(value, (str, UserString)) and
                 len(value) <= 64), \
                "The 'producer_session' field must be string value " \
                'not longer than 64'
        self._producer_session = value
