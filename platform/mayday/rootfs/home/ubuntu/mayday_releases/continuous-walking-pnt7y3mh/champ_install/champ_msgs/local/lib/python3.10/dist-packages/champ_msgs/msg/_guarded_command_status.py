# generated from rosidl_generator_py/resource/_idl.py.em
# with input from champ_msgs:msg/GuardedCommandStatus.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_GuardedCommandStatus(type):
    """Metaclass of message 'GuardedCommandStatus'."""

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
            module = import_type_support('champ_msgs')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'champ_msgs.msg.GuardedCommandStatus')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__guarded_command_status
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__guarded_command_status
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__guarded_command_status
            cls._TYPE_SUPPORT = module.type_support_msg__msg__guarded_command_status
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__guarded_command_status

            from geometry_msgs.msg import Twist
            if Twist.__class__._TYPE_SUPPORT is None:
                Twist.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class GuardedCommandStatus(metaclass=Metaclass_GuardedCommandStatus):
    """Message class 'GuardedCommandStatus'."""

    __slots__ = [
        '_protocol_version',
        '_controller_session',
        '_host_boot_id',
        '_bridge_epoch',
        '_evaluated_ns',
        '_generation',
        '_sequence',
        '_synchronized',
        '_active',
        '_gait_zero',
        '_deadline_ns',
        '_reason',
        '_last_operation',
        '_last_request_generation',
        '_last_request_sequence',
        '_last_request_issued_ns',
        '_last_request_accepted',
        '_velocity',
        '_guided_handoff_supported',
    ]

    _fields_and_field_types = {
        'protocol_version': 'uint32',
        'controller_session': 'string<64>',
        'host_boot_id': 'string<64>',
        'bridge_epoch': 'string<64>',
        'evaluated_ns': 'int64',
        'generation': 'uint64',
        'sequence': 'uint64',
        'synchronized': 'boolean',
        'active': 'boolean',
        'gait_zero': 'boolean',
        'deadline_ns': 'int64',
        'reason': 'string<96>',
        'last_operation': 'uint8',
        'last_request_generation': 'uint64',
        'last_request_sequence': 'uint64',
        'last_request_issued_ns': 'int64',
        'last_request_accepted': 'boolean',
        'velocity': 'geometry_msgs/Twist',
        'guided_handoff_supported': 'boolean',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
        rosidl_parser.definition.BoundedString(64),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BoundedString(96),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('int64'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'Twist'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.protocol_version = kwargs.get('protocol_version', int())
        self.controller_session = kwargs.get('controller_session', str())
        self.host_boot_id = kwargs.get('host_boot_id', str())
        self.bridge_epoch = kwargs.get('bridge_epoch', str())
        self.evaluated_ns = kwargs.get('evaluated_ns', int())
        self.generation = kwargs.get('generation', int())
        self.sequence = kwargs.get('sequence', int())
        self.synchronized = kwargs.get('synchronized', bool())
        self.active = kwargs.get('active', bool())
        self.gait_zero = kwargs.get('gait_zero', bool())
        self.deadline_ns = kwargs.get('deadline_ns', int())
        self.reason = kwargs.get('reason', str())
        self.last_operation = kwargs.get('last_operation', int())
        self.last_request_generation = kwargs.get('last_request_generation', int())
        self.last_request_sequence = kwargs.get('last_request_sequence', int())
        self.last_request_issued_ns = kwargs.get('last_request_issued_ns', int())
        self.last_request_accepted = kwargs.get('last_request_accepted', bool())
        from geometry_msgs.msg import Twist
        self.velocity = kwargs.get('velocity', Twist())
        self.guided_handoff_supported = kwargs.get('guided_handoff_supported', bool())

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
        if self.protocol_version != other.protocol_version:
            return False
        if self.controller_session != other.controller_session:
            return False
        if self.host_boot_id != other.host_boot_id:
            return False
        if self.bridge_epoch != other.bridge_epoch:
            return False
        if self.evaluated_ns != other.evaluated_ns:
            return False
        if self.generation != other.generation:
            return False
        if self.sequence != other.sequence:
            return False
        if self.synchronized != other.synchronized:
            return False
        if self.active != other.active:
            return False
        if self.gait_zero != other.gait_zero:
            return False
        if self.deadline_ns != other.deadline_ns:
            return False
        if self.reason != other.reason:
            return False
        if self.last_operation != other.last_operation:
            return False
        if self.last_request_generation != other.last_request_generation:
            return False
        if self.last_request_sequence != other.last_request_sequence:
            return False
        if self.last_request_issued_ns != other.last_request_issued_ns:
            return False
        if self.last_request_accepted != other.last_request_accepted:
            return False
        if self.velocity != other.velocity:
            return False
        if self.guided_handoff_supported != other.guided_handoff_supported:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def protocol_version(self):
        """Message field 'protocol_version'."""
        return self._protocol_version

    @protocol_version.setter
    def protocol_version(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'protocol_version' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'protocol_version' field must be an unsigned integer in [0, 4294967295]"
        self._protocol_version = value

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
    def evaluated_ns(self):
        """Message field 'evaluated_ns'."""
        return self._evaluated_ns

    @evaluated_ns.setter
    def evaluated_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'evaluated_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'evaluated_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._evaluated_ns = value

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
    def synchronized(self):
        """Message field 'synchronized'."""
        return self._synchronized

    @synchronized.setter
    def synchronized(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'synchronized' field must be of type 'bool'"
        self._synchronized = value

    @builtins.property
    def active(self):
        """Message field 'active'."""
        return self._active

    @active.setter
    def active(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'active' field must be of type 'bool'"
        self._active = value

    @builtins.property
    def gait_zero(self):
        """Message field 'gait_zero'."""
        return self._gait_zero

    @gait_zero.setter
    def gait_zero(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'gait_zero' field must be of type 'bool'"
        self._gait_zero = value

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
    def reason(self):
        """Message field 'reason'."""
        return self._reason

    @reason.setter
    def reason(self, value):
        if __debug__:
            from collections import UserString
            assert \
                (isinstance(value, (str, UserString)) and
                 len(value) <= 96), \
                "The 'reason' field must be string value " \
                'not longer than 96'
        self._reason = value

    @builtins.property
    def last_operation(self):
        """Message field 'last_operation'."""
        return self._last_operation

    @last_operation.setter
    def last_operation(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'last_operation' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'last_operation' field must be an unsigned integer in [0, 255]"
        self._last_operation = value

    @builtins.property
    def last_request_generation(self):
        """Message field 'last_request_generation'."""
        return self._last_request_generation

    @last_request_generation.setter
    def last_request_generation(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'last_request_generation' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'last_request_generation' field must be an unsigned integer in [0, 18446744073709551615]"
        self._last_request_generation = value

    @builtins.property
    def last_request_sequence(self):
        """Message field 'last_request_sequence'."""
        return self._last_request_sequence

    @last_request_sequence.setter
    def last_request_sequence(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'last_request_sequence' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'last_request_sequence' field must be an unsigned integer in [0, 18446744073709551615]"
        self._last_request_sequence = value

    @builtins.property
    def last_request_issued_ns(self):
        """Message field 'last_request_issued_ns'."""
        return self._last_request_issued_ns

    @last_request_issued_ns.setter
    def last_request_issued_ns(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'last_request_issued_ns' field must be of type 'int'"
            assert value >= -9223372036854775808 and value < 9223372036854775808, \
                "The 'last_request_issued_ns' field must be an integer in [-9223372036854775808, 9223372036854775807]"
        self._last_request_issued_ns = value

    @builtins.property
    def last_request_accepted(self):
        """Message field 'last_request_accepted'."""
        return self._last_request_accepted

    @last_request_accepted.setter
    def last_request_accepted(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'last_request_accepted' field must be of type 'bool'"
        self._last_request_accepted = value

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
    def guided_handoff_supported(self):
        """Message field 'guided_handoff_supported'."""
        return self._guided_handoff_supported

    @guided_handoff_supported.setter
    def guided_handoff_supported(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'guided_handoff_supported' field must be of type 'bool'"
        self._guided_handoff_supported = value
