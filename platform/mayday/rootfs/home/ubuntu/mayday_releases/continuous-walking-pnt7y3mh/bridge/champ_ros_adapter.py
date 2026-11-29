"""ROS message adapter; construction alone does not start ROS or publish."""
from collections import OrderedDict
from ack_timing import AckTimings
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
import threading
import status_timing
import time
from champ_msgs.msg import GuardedCommand, GuardedCommandStatus


class ChampTransport:
    def __init__(self, node, emergency_zero, *, clock=time.monotonic_ns, on_status=None):
        self.on_status = on_status
        self.clock = clock
        self.emergency_zero = emergency_zero
        self.lock = threading.Lock()
        self.latest = None
        self.received = 0
        # Single-flight commands need very little history. This stores only
        # controller-issued acceptance, never publication-derived evidence.
        self.acceptances = OrderedDict()
        self.ack_timings = AckTimings()
        self.retired_sessions = set()
        self.status_history_fault = False
        self.publisher = node.create_publisher(GuardedCommand, '/guarded_command', 1)
        self.status_callback_group = MutuallyExclusiveCallbackGroup()
        self.subscription = node.create_subscription(
            GuardedCommandStatus, '/guarded_command/status', self.receive, 1,
            callback_group=self.status_callback_group)

    def receive(self, msg, info=None):
        entered = self.clock()
        # DDS timestamps are wall-clock metadata. Never subtract them from
        # monotonic timestamps or use them for command/ACK authorization.
        wall = time.time_ns()
        fields = ['protocol_version', 'controller_session', 'host_boot_id', 'bridge_epoch',
                  'evaluated_ns', 'generation', 'sequence', 'synchronized', 'active',
                  'gait_zero', 'deadline_ns', 'reason', 'last_operation', 'guided_handoff_supported',
                  'last_request_generation', 'last_request_sequence',
                  'last_request_issued_ns', 'last_request_accepted']
        state = {k: getattr(msg, k) for k in fields}
        state.update(linear_x=msg.velocity.linear.x, linear_y=msg.velocity.linear.y,
                     angular_z=msg.velocity.angular.z)
        diagnostic_packet = dict(controller_session=state['controller_session'],
            host_boot_id=state['host_boot_id'],bridge_epoch=state['bridge_epoch'],
            operation=state['last_operation'],generation=state['last_request_generation'],
            sequence=state['last_request_sequence'],issued_ns=state['last_request_issued_ns'],
            deadline_ns=state['deadline_ns'])
        self.record_ack_event(diagnostic_packet,
            first_callback_enter_ns=entered,last_callback_enter_ns=entered,
            first_callback_wall_ns=wall,
            first_native_evaluated_ns=state['evaluated_ns'],
            last_native_evaluated_ns=state['evaluated_ns'],
            native_request_accepted=state['last_request_accepted'],
            callback_info_present=info is not None,
            native_received_ns=getattr(msg,'diagnostic_request_received_ns',None),
            native_decided_ns=getattr(msg,'diagnostic_request_decided_ns',None),
            first_native_publish_ns=getattr(msg,'diagnostic_status_publish_ns',None))
        with self.lock:
            if self.status_history_fault:
                return
            if self.latest:
                previous = self.latest
                if state['controller_session'] != previous['controller_session']:
                    if state['controller_session'] in self.retired_sessions:
                        return
                    if len(self.retired_sessions) >= 64:
                        self.status_history_fault = True
                        self.latest = None
                        self.acceptances.clear()
                        return
                    self.retired_sessions.add(previous['controller_session'])
                    self.acceptances.clear()
                elif state['evaluated_ns'] < previous['evaluated_ns']:
                    return  # A delayed packet must not resurrect active state.
                elif (state['evaluated_ns'] == previous['evaluated_ns']
                      and self._ack_key(state, status=True) == self._ack_key(previous, status=True)
                      and previous['active'] is False and state['active'] is True):
                    return  # Equal-time ambiguity cannot resurrect authority.
                elif state == previous:
                    return  # Duplicate delivery cannot refresh evidence age.
            self.latest, self.received = state, self.clock()
            if state['last_request_accepted'] is True:
                key = self._ack_key(state, status=True)
                self.acceptances[key] = dict(state)
                correlated = self.clock()
                self.acceptances.move_to_end(key)
                while len(self.acceptances) > 8:
                    self.acceptances.popitem(last=False)
        if state['last_request_accepted'] is True:
            self.record_ack_event(diagnostic_packet,first_correlated_ns=correlated,
                                  last_correlated_ns=correlated)
        if self.on_status:
            self.on_status(state)

    @staticmethod
    def _ack_key(value, *, status=False):
        fields = ('controller_session', 'host_boot_id', 'bridge_epoch')
        request = ('last_operation', 'last_request_generation',
                   'last_request_sequence', 'last_request_issued_ns') if status else (
                   'operation', 'generation', 'sequence', 'issued_ns')
        return tuple(value[k] for k in fields + request)

    def record_ack_take(self,msg,info):
        # Humble discards MessageInfo before the callback. This hook retains it
        # at the SAME executor take boundary without changing delivery/scheduling.
        taken=self.clock()
        packet=dict(controller_session=msg.controller_session,host_boot_id=msg.host_boot_id,
            bridge_epoch=msg.bridge_epoch,operation=msg.last_operation,
            generation=msg.last_request_generation,sequence=msg.last_request_sequence,
            issued_ns=msg.last_request_issued_ns,deadline_ns=msg.deadline_ns)
        get=(info.get if isinstance(info,dict)else lambda name:getattr(info,name,None))
        self.record_ack_event(packet,first_executor_take_ns=taken,last_executor_take_ns=taken,
            first_dds_source_wall_ns=get('source_timestamp'),
            first_dds_received_wall_ns=get('received_timestamp'))

    def record_ack_event(self, packet, *, waiter=None, **fields):
        try:
            return self.ack_timings.event(packet,waiter=waiter,**fields)
        except Exception:
            return None  # Diagnostic loss cannot alter control or receipt age.

    def acknowledgement(self, packet):
        with self.lock:
            state = self.acceptances.get(self._ack_key(packet))
            if not state or not self.latest:
                return None
            now = self.clock()
            if (state['controller_session'] != self.latest['controller_session']
                    or not 0 <= now - state['evaluated_ns'] < 250_000_000):
                return None
            return dict(state)

    def snapshot(self):
        trace = status_timing.current()
        if trace is None:
            with self.lock:
                return (dict(self.latest) if self.latest else None), self.received
        trace.mark('transport_lock_wait_start')
        with self.lock:
            trace.mark('transport_lock_acquired')
            result = (dict(self.latest) if self.latest else None), self.received
            trace.mark('transport_copy_end')
        trace.mark('transport_lock_released')
        try:
            trace.cache = dict(received_ns=result[1],
                evaluated_ns=result[0].get('evaluated_ns') if result[0] else None)
        except Exception:
            pass
        return result

    def publish(self, packet):
        self.record_ack_event(packet,first_publish_call_ns=self.clock())
        msg = GuardedCommand()
        for field in ['operation', 'controller_session', 'host_boot_id', 'bridge_epoch',
                      'generation', 'sequence', 'issued_ns', 'start_ns', 'deadline_ns']:
            setattr(msg, field, packet[field])
        for field in ['previous_generation','source_stamp_ns','guidance_scope','producer_session']:
            setattr(msg,field,packet.get(field,'' if field in ('guidance_scope','producer_session') else 0))
        msg.velocity.linear.x = float(packet['linear_x'])
        msg.velocity.linear.y = float(packet['linear_y'])
        msg.velocity.angular.z = float(packet['angular_z'])
        self.record_ack_event(packet,first_publication_enter_ns=self.clock())
        published=False
        try:
            self.publisher.publish(msg)
            published=True
        finally:
            self.record_ack_event(packet,publication_return_ns=self.clock(),publication_succeeded=published)
