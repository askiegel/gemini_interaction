"""Bounded ACK metadata; never command authority, a retry, or a timer.

Control/callback writers use try-lock and drop diagnostics under contention.
Durability uses the existing status_timing collector, only off the ACK path.
"""
import copy
import hashlib
import threading
from collections import OrderedDict
from pathlib import Path

MAX_PACKETS = 96
MAX_WAITERS = 4
IDENTITY = ('controller_session', 'host_boot_id', 'bridge_epoch', 'operation',
            'generation', 'sequence', 'issued_ns')


class AckTimings:
    def __init__(self):
        self.lock = threading.Lock()
        self.records = OrderedDict()
        self.dropped = 0
        self.waiter_serial = 0
        self.sink = None

    @staticmethod
    def key(packet):
        key = tuple(packet[k] for k in IDENTITY)
        if any(type(v) is not str or not 1 <= len(v) <= 64 for v in key[:3]):
            raise ValueError('diagnostic_identity_invalid')
        if any(type(v) is not int or not 0 <= v < 2**64 for v in key[3:]):
            raise ValueError('diagnostic_integer_invalid')
        return key

    def event(self, packet, *, waiter=None, **fields):
        if not self.lock.acquire(blocking=False):
            self.dropped = min(self.dropped+1, 2**31-1)
            return None
        notification = None
        try:
            key = self.key(packet)
            row = self.records.get(key)
            if row is None:
                row = {k: v for k, v in zip(IDENTITY, key)}
                row.update(start_ns=packet.get('start_ns'), deadline_ns=packet.get('deadline_ns'), waiters={})
                self.records[key] = row
                while len(self.records) > MAX_PACKETS:
                    self.records.popitem(last=False)
            target = row
            if waiter is not None:
                if waiter not in row['waiters'] and len(row['waiters']) >= MAX_WAITERS:
                    self.dropped = min(self.dropped+1, 2**31-1)
                    return None
                target = row['waiters'].setdefault(waiter, {})
            for name, value in fields.items():
                if len(name) > 64 or not (value is None or type(value) in (bool,int)
                        or type(value) is str and len(value) <= 80):
                    continue
                if name.startswith('first_') and name in target:
                    continue
                target[name] = value
            failed = [(ident,w) for ident,w in row['waiters'].items() if w.get('outcome')=='controller_ack_timeout']
            if (failed and 'first_callback_enter_ns' in row and self.sink is not None
                    and not row.get('timeout_retention_submitted')):
                row['timeout_retention_submitted']=True
                ident,w=failed[0]
                packet_copy={k:copy.deepcopy(v) for k,v in row.items() if k!='waiters'}
                packet_copy['waiters']={ident:copy.deepcopy(w)}
                mission='native-ack-'+hashlib.sha256(row['bridge_epoch'].encode()).hexdigest()[:16]
                notification=dict(kind='native_ack_timing',version=1,diagnostic_only=True,
                    mission_id=mission,event='timeout_receipt_or_processing',packet=packet_copy,
                    dropped=self.dropped)
            return key
        finally:
            self.lock.release()
            if notification is not None:
                try:self.sink(notification)
                except Exception:pass  # Existing bounded queue; no control dependency.

    def begin(self, packet, started, limit, zero):
        # Serial is diagnostic only; no motion counter or generation is changed.
        self.waiter_serial = (self.waiter_serial+1) % (2**31)
        waiter = str(started)+':'+str(threading.get_ident())+':'+str(self.waiter_serial)
        self.event(packet, waiter=waiter, started_ns=started, limit_ns=limit,
                   zero=bool(zero), notification='existing_5ms_poll_no_notification')
        return waiter

    def snapshot(self):
        if not self.lock.acquire(blocking=False):
            return dict(version=1, diagnostic_only=True, available=False,
                        reason='diagnostic_cache_busy', dropped=self.dropped)
        try:
            return dict(version=1, diagnostic_only=True, available=True,
                        monotonic_domain='robot_host_boot_CLOCK_MONOTONIC',
                        maximum_packets=MAX_PACKETS, maximum_waiters=MAX_WAITERS,
                        dropped=self.dropped, packets=copy.deepcopy(list(self.records.values())))
        finally:
            self.lock.release()

    def command_reports(self, result):
        packets = []
        if self.lock.acquire(blocking=False):
            try:
                packets = copy.deepcopy([p for p in self.records.values() if
                    p['controller_session'] == result.get('controller_session') and
                    p['bridge_epoch'] == result.get('bridge_epoch') and
                    p['generation'] == result.get('generation')])
            finally:
                self.lock.release()
        snapshot = dict(dropped=self.dropped)
        failure = [p for p in packets if any(w.get('ok') is False for w in p['waiters'].values())]
        def elapsed(p):
            return max((w.get('returned_ns',0)-w.get('started_ns',0) for w in p['waiters'].values()),default=0)
        selected = [max(failure or packets, key=elapsed)] if packets else []
        stop = [p for p in packets if p['operation']==3]
        if stop and stop[-1] not in selected:
            selected.append(stop[-1])
        scope = result.get('bridge_epoch') or 'unavailable'
        mission = 'native-ack-'+hashlib.sha256(scope.encode()).hexdigest()[:16]
        base = dict(kind='native_ack_timing',version=1,diagnostic_only=True,
                    mission_id=mission,dropped=snapshot.get('dropped',0))
        summary = dict(base, event='command_result',state=result.get('state'),
            reason=result.get('reason'),stop_reason=result.get('stop_reason'),
            controller_gait_zero=result.get('controller_gait_zero'),
            controller_session=result.get('controller_session'),bridge_epoch=result.get('bridge_epoch'),
            generation=result.get('generation'),start_ns=result.get('start_ns'),deadline_ns=result.get('deadline_ns'),
            stop_certificate=result.get('stop_certificate'))
        reports=[summary]
        for packet in selected:
            waiters=packet.get('waiters')or{}
            for ident,wait in (list(waiters.items())or[(None,None)]):
                row={k:v for k,v in packet.items()if k!='waiters'}
                row['waiters']={ident:wait}if ident is not None else{}
                reports.append(dict(base,event='packet_timing',packet=row,
                    packet_waiter_count=len(waiters)))
        return reports


def retention_collector(existing=None):
    # Reuse status_timing's bounded queue, asynchronous writer and capped archive.
    # Separate archive subdirectory preserves the existing status evidence files.
    import status_timing
    if existing is not None and existing.enabled:
        old = existing.archive
        native = status_timing.Archive(old.directory/'native-ack')
        class RoutedArchive:
            def append(self, record):
                return (native if record.get('kind')=='native_ack_timing' else old).append(record)
        existing.archive = RoutedArchive()
        return existing
    return status_timing.Collector(enabled=True,archive=status_timing.Archive(
        Path.home()/'.local/state/find-marvin-status-evidence/native-ack'))


def timing_executor_class():
    """Preserve Humble's take/execute behavior; retain discarded RMW metadata.

    Same thread count, callback groups, message and callback. Only the existing
    guarded-status subscription receives this non-authoritative timing hook.
    """
    from rclpy.executors import MultiThreadedExecutor
    class AckTimingExecutor(MultiThreadedExecutor):
        def __init__(self, *, ack_transport, **kwargs):
            super().__init__(**kwargs)
            self.ack_transport=ack_transport
        def _take_subscription(self, sub):
            if sub is not self.ack_transport.subscription:
                return super()._take_subscription(sub)
            with sub.handle:
                taken=sub.handle.take_message(sub.msg_type, sub.raw)
            if taken is not None:
                try:self.ack_transport.record_ack_take(taken[0],taken[1])
                except Exception:pass
                return taken[0]
            return None
    return AckTimingExecutor
