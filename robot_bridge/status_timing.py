"""Opt-in, bounded GET/status timings. Never a status or motion authority.

Only the explicit diagnostic header is sampled, at most 16 times in 60 seconds.
The callback path only reads thread-local state; it never logs or queues records.
"""
import json
import math
import os
import queue
import sys
import threading
import time
import uuid
import hashlib
import re
from collections import OrderedDict
from pathlib import Path

MAX_REQUESTS = 16
WINDOW_NS = 60_000_000_000
HEADER = 'X-Mayday-Status-Request-ID'
CLIENT_HEADER = 'X-Mayday-Status-Client-ID'
MISSION_HEADER = 'X-Mayday-Status-Mission-ID'
MISSION_REQUESTS = 512
MISSION_WINDOW_NS = 900_000_000_000
ARCHIVE_MISSIONS = 4
ARCHIVE_BYTES = 5 * 1024 * 1024
ARCHIVE_RECORDS = 1024
RECORD_BYTES = 4096
_MISSION = re.compile(r'[A-Za-z0-9_-]{1,64}\Z')
_CLIENT = re.compile(r'[a-f0-9]{32}\Z')
_CLIENT_COLLECTOR = None
_CLIENT_LOCK = threading.Lock()
_LOCAL = threading.local()
_NATIVE_FIELDS = ('available', 'controller_session', 'bridge_epoch', 'evaluated_ns',
                  'generation', 'sequence', 'effective_age_seconds', 'active',
                  'gait_zero', 'command_pending', 'admission_quarantined', 'protocol_version',
                  'linear_x', 'linear_y', 'angular_z', 'deadline_ns')


def current():
    return getattr(_LOCAL, 'trace', None)


def mark(name):
    trace = current()
    if trace is not None:
        trace.mark(name)


def call(name, function, *args, **kwargs):
    trace = current()
    if trace is None:
        return function(*args, **kwargs)
    trace.mark(name + '_start')
    try:
        result = function(*args, **kwargs)
        if name == 'native_manager' and isinstance(result, dict):
            # Allowlist only: no request headers, bodies, tokens, speech or images.
            try:
                for key in _NATIVE_FIELDS:
                    if key not in result:
                        continue
                    value = result[key]
                    valid = (value is None or type(value) is bool
                        or type(value) is int and value.bit_length() <= 64
                        or type(value) is float and math.isfinite(value)
                        or type(value) is str and len(value) <= 128)
                    if valid:
                        trace.native[key] = value
                    else:
                        trace.unavailable_native_fields.append(key)
            except Exception:
                pass
        return result
    finally:
        trace.mark(name + '_end')


class Trace:
    def __init__(self, request_id, collector, environ):
        self.request_id, self.collector = request_id, collector
        self.times = {}
        self.native = {}
        self.cache = {}
        self.unavailable_native_fields = []
        self.closed = False
        self.client_id = environ.get('HTTP_X_MAYDAY_STATUS_CLIENT_ID')
        self.mission_id = environ.get('HTTP_X_MAYDAY_STATUS_MISSION_ID')
        if not isinstance(self.client_id,str) or not _CLIENT.fullmatch(self.client_id): self.client_id=None
        if not isinstance(self.mission_id,str) or not _MISSION.fullmatch(self.mission_id): self.mission_id=None
        for key in ('worker_entry_ns', 'http_handler_entry_ns'):
            value = environ.get('mayday.status_timing.' + key)
            if type(value) is int:
                self.times[key] = value
        self.mark('wsgi_entry')

    def mark(self, name):
        # Fixed call sites, bounded number of scalars. Timing failure cannot
        # suppress the operation being measured or replace its result.
        try:
            if name in self.times or len(self.times) < 32:
                self.times[name] = time.monotonic_ns()
        except Exception:
            pass

    def finish(self):
        if self.closed:
            return
        self.closed = True
        self.mark('iterable_closed')
        try:
            self.collector.submit(dict(kind='bridge_status_timing', version=1,
            client_request_id=self.client_id, mission_id=self.mission_id,
            request_id=self.request_id, pid=os.getpid(), host_boot_id=self.collector.host_boot_id,
            monotonic_ns=dict(self.times),
            native=dict(self.native), cache=dict(self.cache), unavailable_native_fields=list(self.unavailable_native_fields),
            response_write_completed=('response_iteration_complete' in self.times and
                                      'response_write_returned' in self.times)))
        except Exception:
            pass


class Archive:
    """Metadata only; worker-owned, four mission files outside journal rotation.

    A full mission file is never overwritten. Old missions are removed only as
    the fifth distinct mission is written. Missing persistence is not authority.
    """
    def __init__(self, directory=None):
        self.directory=Path(directory or os.getenv('FIND_MARVIN_STATUS_EVIDENCE_DIR')
            or Path.home()/'.local/state/find-marvin-status-evidence')
        self.counts={}
        self.failure_pinned=False

    def append(self, record):
        mission=record.get('mission_id') or 'manual-probe'
        if not isinstance(mission,str) or not _MISSION.fullmatch(mission): return False
        line=json.dumps(record,separators=(',',':'),allow_nan=False).encode()+b'\n'
        if len(line)>RECORD_BYTES: return False
        self.directory.mkdir(mode=0o700,parents=True,exist_ok=True)
        if record.get('kind')=='client_status_verification_refusal' and not self.failure_pinned:
            # First failure of this Runtime lifetime survives mission eviction.
            pin=self.directory/'first-status-refusal.json'
            fd=os.open(str(pin)+'.tmp',os.O_WRONLY|os.O_CREAT|os.O_TRUNC|os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
            try:
                with os.fdopen(fd,'wb',closefd=False) as output:
                    output.write(line);output.flush();os.fdatasync(fd)
            finally:os.close(fd)
            os.replace(str(pin)+'.tmp',pin)
            self.failure_pinned=True
        path=self.directory/('mission-'+hashlib.sha256(mission.encode()).hexdigest()[:24]+'.jsonl')
        if not path.exists():
            files=sorted(self.directory.glob('mission-*.jsonl'),key=lambda p:p.stat().st_mtime_ns)
            for old in files[:max(0,len(files)-ARCHIVE_MISSIONS+1)]: old.unlink()
        fd=os.open(path,os.O_WRONLY|os.O_CREAT|os.O_APPEND|os.O_CLOEXEC|os.O_NOFOLLOW,0o600)
        try:
            if os.fstat(fd).st_size+len(line)>ARCHIVE_BYTES: return False
            # Also cap records across process restarts; no unbounded scan.
            if path not in self.counts and os.fstat(fd).st_size:
                with path.open('rb') as source:
                    self.counts[path]=sum(1 for _ in source)
            if self.counts.get(path,0)>=ARCHIVE_RECORDS: return False
            with os.fdopen(fd,'ab',closefd=False) as output:
                output.write(line); output.flush(); os.fdatasync(fd)
            self.counts[path]=self.counts.get(path,0)+1
            self.counts={k:v for k,v in self.counts.items() if k.exists()}
            return True
        finally: os.close(fd)


class Collector:
    def __init__(self, *, enabled=False, sink=None, archive=None):
        self.enabled = enabled
        self.lock = threading.Lock()
        self.records = queue.Queue(maxsize=MAX_REQUESTS)
        self.session = uuid.uuid4().hex[:12]
        try:
            with open('/proc/sys/kernel/random/boot_id') as boot:
                self.host_boot_id = boot.read(64).strip()
        except OSError:
            self.host_boot_id = None
        self.count = 0
        self.deadline = None
        self.missions = OrderedDict()
        self.dropped = 0
        self.persistence_failures = 0
        self.archive = archive if archive is not None else Archive()
        self.sink = sink or self._journal
        self.worker = None
        if enabled:
            self.worker = threading.Thread(target=self._consume, daemon=True,
                                           name='bridge-status-timing-log')
            try:
                self.worker.start()
            except Exception:
                self.enabled = False

    @staticmethod
    def _journal(record):
        print('bridge_status_timing ' + json.dumps(record, separators=(',', ':'),
                                                 allow_nan=False), file=sys.stderr, flush=True)

    def reserve(self, environ):
        if (not self.enabled or environ.get('REQUEST_METHOD') != 'GET'
                or environ.get('PATH_INFO') != '/status'
                or environ.get('HTTP_X_MAYDAY_STATUS_PROBE') != '1'):
            return None
        with self.lock:
            now = time.monotonic_ns()
            mission=environ.get('HTTP_X_MAYDAY_STATUS_MISSION_ID')
            client=environ.get('HTTP_X_MAYDAY_STATUS_CLIENT_ID')
            if (isinstance(mission,str) and _MISSION.fullmatch(mission)
                    and isinstance(client,str) and _CLIENT.fullmatch(client)):
                if mission not in self.missions:
                    if len(self.missions)>=ARCHIVE_MISSIONS: self.missions.popitem(last=False)
                    self.missions[mission]=[0,now+MISSION_WINDOW_NS]
                budget=self.missions[mission]
                if budget[0]>=MISSION_REQUESTS or now>=budget[1]: return None
                budget[0]+=1
                return Trace(self.session+'-m'+str(budget[0])+'-'+client,self,environ)
            if self.count >= MAX_REQUESTS or (self.deadline is not None and now >= self.deadline):
                return None
            if self.deadline is None:
                self.deadline = now + WINDOW_NS
            self.count += 1
            return Trace(self.session + '-' + str(self.count), self, environ)

    def submit(self, record):
        try:
            if len(json.dumps(record,separators=(',',':'),allow_nan=False).encode())+1>RECORD_BYTES:
                self.dropped += 1
                return
            self.records.put_nowait(record)
        except (queue.Full,ValueError,TypeError):
            self.dropped += 1

    def _consume(self):
        while True:
            record = self.records.get()
            try:
                try:
                    durable=self.archive.append(record)
                except Exception: durable=False
                if not durable: self.persistence_failures += 1
                self.sink(dict(record,durable_retained=durable,
                    persistence_failures=self.persistence_failures,dropped_records=self.dropped))
            except Exception:
                self.dropped += 1
            finally:
                self.records.task_done()


class TimedIterable:
    def __init__(self, iterable, trace):
        self.iterable, self.trace = iterable, trace

    def __iter__(self):
        for chunk in self.iterable:
            self.trace.mark('response_write_start')
            yield chunk
            # Werkzeug's write(data) + flush have returned before it resumes
            # this iterator. This is NOT delivery to or receipt by the client.
            self.trace.mark('response_write_returned')
        self.trace.mark('response_iteration_complete')

    def close(self):
        try:
            close = getattr(self.iterable, 'close', None)
            if close is not None:
                close()
        finally:
            # Werkzeug closes after its read-socket drain; keep this separate.
            self.trace.finish()


class Middleware:
    def __init__(self, application, collector):
        self.application, self.collector = application, collector

    def __call__(self, environ, start_response):
        try:
            trace = self.collector.reserve(environ)
        except Exception:
            trace = None
        if trace is None:
            return self.application(environ, start_response)
        previous = current()
        _LOCAL.trace = trace
        def response(status, headers, exc_info=None):
            trace.mark('start_response')
            return start_response(status, list(headers) + [(HEADER, trace.request_id)], exc_info)
        try:
            iterable = self.application(environ, response)
            trace.mark('wsgi_return')
            return TimedIterable(iterable, trace)
        except BaseException:
            trace.mark('wsgi_exception')
            trace.finish()
            raise
        finally:
            _LOCAL.trace = previous


def install(app):
    collector = Collector(enabled=os.getenv('BRIDGE_STATUS_TIMING') == '1')
    app.wsgi_app = Middleware(app.wsgi_app, collector)
    return collector


def request_handler():
    from werkzeug.serving import WSGIRequestHandler
    class TimingRequestHandler(WSGIRequestHandler):
        def setup(self):
            self._status_worker_entry_ns = time.monotonic_ns()
            return super().setup()

        def handle_one_request(self):
            self._status_http_entry_ns = time.monotonic_ns()
            return super().handle_one_request()

        def make_environ(self):
            environ = super().make_environ()
            environ['mayday.status_timing.worker_entry_ns'] = self._status_worker_entry_ns
            environ['mayday.status_timing.http_handler_entry_ns'] = self._status_http_entry_ns
            return environ
    return TimingRequestHandler


def client_collector():
    global _CLIENT_COLLECTOR
    if _CLIENT_COLLECTOR is not None: return _CLIENT_COLLECTOR
    with _CLIENT_LOCK:
        if _CLIENT_COLLECTOR is None: _CLIENT_COLLECTOR=Collector(enabled=True)
        return _CLIENT_COLLECTOR


def client_trace(context):
    mission=context.get('mission_id')
    if not isinstance(mission,str) or not _MISSION.fullmatch(mission): return None
    return dict(kind='client_status_timing',version=1,mission_id=mission,
        robot_id='mayday',phase=('initial_stop_preparation'
            if context.get('phase')=='initial_stop_preparation' else 'post_stop'),client_request_id=uuid.uuid4().hex,
        utc_ns=time.time_ns(),monotonic_ns={'verification_entry':time.monotonic_ns()})


def client_mark(trace, name):
    if trace is not None:
        try: trace['monotonic_ns'][name]=time.monotonic_ns()
        except Exception: pass
