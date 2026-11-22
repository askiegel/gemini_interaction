"""Read-only, explicitly bound HTTP sensor sources. No ROS/control client.

DDS isolation is the origin boundary. These checks fail closed if the paired
camera relay does not attest its commissioned domain/identity and unique local
publishers. They are provenance checks, not cryptographic authentication.
"""
import http.client
import json
import math
import re
import time
import threading
import urllib.request
import urllib.error
from urllib.parse import urlparse
from pathlib import Path

SOURCES = json.loads(Path(__file__).with_name("sensor_sources.json").read_text())
COMPATIBILITY_HOSTS = frozenset(("192.168.68.142", "192.168.68.101", "192.168.137.20", "192.168.137.95"))
MAX_IMAGE = 2 * 1024 * 1024
MAX_JSON = 1024 * 1024


class SensorUnavailable(ValueError):
    pass


class CameraJpegBodyTimeout(TimeoutError):
    """The upstream JPEG response started successfully but its body stalled."""


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class RobotSourceHTTPHandler(urllib.request.HTTPHandler):
    """Bind commissioned forwarded endpoints to the existing WSL loopback path."""
    def http_open(self, request):
        endpoints = {urlparse(source[key]).netloc for source in SOURCES.values()
                     for key in ("bridge_url", "camera_url")}
        def connection(host, **kwargs):
            if request.host in endpoints and urlparse(request.full_url).hostname in COMPATIBILITY_HOSTS:
                kwargs["source_address"] = ("127.0.0.1", 0)
            if (request.host in endpoints and
                    urlparse(request.full_url).path=='/camera/latest.jpg'):
                class CameraConnection(http.client.HTTPConnection):
                    def connect(self):
                        ordinary=self.timeout
                        started=time.monotonic()
                        # Allow the first TCP SYN retransmission. Header/body
                        # reads retain their original timeout; no HTTP retry.
                        self.timeout=max(float(ordinary),1.5)
                        try:
                            super().connect()
                            request._camera_connected_monotonic=time.monotonic()
                            self.sock.settimeout(ordinary)
                        finally:
                            request._camera_connection_seconds=time.monotonic()-started
                            self.timeout=ordinary
                return CameraConnection(host, **kwargs)
            return http.client.HTTPConnection(host, **kwargs)
        return self.do_open(connection, request)


def source_http_opener(*handlers):
    return urllib.request.build_opener(RobotSourceHTTPHandler(), *handlers)


def read_http(url, limit, content_type, *, diagnostics=None):
    request = urllib.request.Request(url, headers={"Cache-Control": "no-cache"}, method="GET")
    if diagnostics is not None:
        for key in ('upstream_elapsed_seconds','headers_elapsed_seconds','body_elapsed_seconds',
                'source_frame_stamp_ns','reported_source_age_seconds','connection_elapsed_seconds'):diagnostics.pop(key,None)
    request_started=time.monotonic()
    try:
        with source_http_opener(NoRedirect).open(request, timeout=1.0) as response:
            if diagnostics is not None:
                diagnostics['headers_elapsed_seconds']=time.monotonic()-request_started
                diagnostics["upstream_http_status"] = response.status
                if content_type=='image/jpeg':
                    sec=response.headers.get('X-Mayday-Source-Stamp-Sec','')
                    ns=response.headers.get('X-Mayday-Source-Stamp-Nanosec','')
                    if sec.isdigit() and ns.isdigit() and len(sec)<=20 and len(ns)<=9 and 0<=int(ns)<1_000_000_000:
                        diagnostics['source_frame_stamp_ns']=int(sec)*1_000_000_000+int(ns)
                    try:age=float(response.headers.get('X-Frame-Age-Seconds','nan'))
                    except (ValueError,TypeError):age=None
                    if finite(age) and age>=0:diagnostics['reported_source_age_seconds']=age
            if response.headers.get_content_type() != content_type:
                raise SensorUnavailable("unexpected_content_type")
            body_started=time.monotonic()
            try:
                data = response.read(limit + 1)
            except TimeoutError as exc:
                if content_type == "image/jpeg" and response.status == 200:
                    raise CameraJpegBodyTimeout(str(exc)) from exc
                raise
            finally:
                if diagnostics is not None:diagnostics['body_elapsed_seconds']=time.monotonic()-body_started
            if not data or len(data) > limit:
                raise SensorUnavailable("invalid_payload_size")
            original=dict(response.headers.items())
            selected_after=getattr(request,'_camera_connected_monotonic',request_started)
            original['_proxy_selection_lower_bound']=str(selected_after)
            original['_proxy_preselect_seconds']=str(max(0.,selected_after-request_started))
            return data, original
    finally:
        if diagnostics is not None:
            diagnostics['upstream_elapsed_seconds']=time.monotonic()-request_started
            if hasattr(request,'_camera_connection_seconds'):
                diagnostics['connection_elapsed_seconds']=request._camera_connection_seconds


def read_json(url, *, diagnostics=None):
    return json.loads(read_http(url, MAX_JSON, "application/json", diagnostics=diagnostics)[0])


def read_image(url, *, diagnostics=None):
    return read_http(url, MAX_IMAGE, "image/jpeg", diagnostics=diagnostics)


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class RobotSensors:
    def __init__(self, sources=None, json_get=None, image_get=None):
        self._provenance = {}
        self._jpeg_inflight = {}
        self._jpeg_lock = threading.Lock()
        self._provenance_locks = {robot: threading.Lock() for robot in ("mayday", "jackie")}
        self.sources = SOURCES if sources is None else sources
        self.json_get = read_json if json_get is None else json_get
        self.image_get = read_image if image_get is None else image_get

    def source(self, robot):
        if robot not in ("mayday", "jackie") or robot not in self.sources:
            raise SensorUnavailable("unknown_robot")
        return self.sources[robot]

    def provenance(self, robot, topic=None, *, diagnostics=None):
        source = self.source(robot)
        # Coalesce simultaneous camera/LiDAR/status provenance reads. Never cache
        # a failure or extend this receipt time when another consumer reads it.
        with self._provenance_locks[robot]:
            saved = self._provenance.get(robot)
            fetched = saved is None or not 0 <= time.monotonic() - saved[0] < .25
            if fetched:
                if diagnostics is not None:
                    diagnostics.update(operation="camera_status_get", upstream_url=source["camera_url"] + "/status",
                                       upstream_http_status=None)
                status = (self.json_get(source["camera_url"] + "/status", diagnostics=diagnostics)
                          if diagnostics is not None and self.json_get is read_json
                          else self.json_get(source["camera_url"] + "/status"))
            else:
                status = saved[1]
            if diagnostics is not None:
                diagnostics.update(operation="camera_provenance_validation", provenance_cached=not fetched)
            identity = status.get("identity", {})
            graph = status.get("graph", {})
            if (identity.get("robot_id") != robot or identity.get("hostname") != source["hostname"]
                    or identity.get("domain_id") != source["domain_id"] or not identity.get("session")
                    or status.get("ros_ready") is not True or graph.get("fresh") is not True
                    or graph.get("domain_id") != source["domain_id"]
                    or (topic is not None and len(graph.get(topic + "_publishers", [])) != 1)):
                self._provenance.pop(robot, None)
                raise SensorUnavailable("source_isolation_unverified")
            if fetched:
                self._provenance[robot] = (time.monotonic(), status)
            return identity, graph

    def _camera_jpeg(self, robot, source, identity, graph, *, diagnostics, share_inflight):
        # Only display callers may join. Every Runtime/raw request selects its
        # own source as before, including after a scoped STOP or source floor.
        key=(robot,source['camera_url'],identity['session'],tuple(graph['camera_publishers']))
        joined=time.monotonic()
        with self._jpeg_lock:
            ticket=self._jpeg_inflight.get(robot) if share_inflight else None
            shared=ticket is not None and ticket['key']==key
            if not shared:
                ticket=dict(key=key,started=joined,done=threading.Event())
                self._jpeg_inflight[robot]=ticket
        if shared:
            if not ticket['done'].wait(timeout=2.):
                raise TimeoutError('camera_inflight_wait_timeout')
            if 'error' in ticket:raise ticket['error']
            body,original=ticket['result'];original=dict(original)
            # Joining happened after the owner's request began. Add that real
            # elapsed interval; the consumer still counts its own transfer time.
            # No source stamp/receipt is fabricated and no freshness is extended.
            anchor=float(original.get('_proxy_selection_lower_bound',ticket['started']))
            if not finite(anchor) or not ticket['started']<=anchor<=time.monotonic():anchor=ticket['started']
            original['_proxy_preselect_seconds']=str(max(0.,anchor-joined))
            age_key=next((k for k in original if k.lower()=='x-frame-age-seconds'),None)
            if age_key is not None:
                original[age_key]=str(float(original[age_key])+max(0.,joined-anchor))
            if diagnostics is not None:diagnostics['shared_inflight']=True
            return body,original,True
        try:
            result=(self.image_get(source['camera_url']+'/camera/latest.jpg',diagnostics=diagnostics)
                if diagnostics is not None and self.image_get is read_image
                else self.image_get(source['camera_url']+'/camera/latest.jpg'))
            ticket['result']=result
            return result[0],result[1],False
        except Exception as error:
            ticket['error']=error
            raise
        finally:
            with self._jpeg_lock:
                if self._jpeg_inflight.get(robot)is ticket:self._jpeg_inflight.pop(robot,None)
                ticket['done'].set()

    def camera(self, robot, *, diagnostics=None, share_inflight=False):
        started = time.monotonic()
        source = self.source(robot)
        if diagnostics is not None:
            diagnostics.update(operation="camera_provenance_validation", upstream_url=source["camera_url"] + "/status",
                               upstream_http_status=None)
        identity, graph = self.provenance(robot, "camera", diagnostics=diagnostics)
        preselect_seconds = time.monotonic() - started
        if diagnostics is not None:
            diagnostics.update(operation="camera_jpeg_get", upstream_url=source["camera_url"] + "/camera/latest.jpg",
                               upstream_http_status=None)
        fetch_started=time.monotonic()
        body, original, shared = self._camera_jpeg(robot,source,identity,graph,
            diagnostics=diagnostics,share_inflight=share_inflight)
        credit=float(original.get('_proxy_preselect_seconds',0.))
        if finite(credit) and 0<=credit<=time.monotonic()-fetch_started:preselect_seconds+=credit
        if diagnostics is not None:
            diagnostics["operation"] = "camera_frame_validation"
        headers = {k.lower(): v for k, v in original.items()}
        if (headers.get("x-robot-id") != robot
                or headers.get("x-ros-domain-id") != str(source["domain_id"])
                or headers.get("x-camera-session") != identity["session"]
                or headers.get("x-camera-publisher-gid") != graph["camera_publishers"][0]):
            raise SensorUnavailable("camera_identity_mismatch")
        age = float(headers.get("x-frame-age-seconds", "nan"))
        if not finite(age) or not 0 <= age < 1.5:
            raise SensorUnavailable("camera_stale")
        if not body or len(body) > MAX_IMAGE:
            raise SensorUnavailable("invalid_payload_size")
        allowed = ("x-robot-id", "x-ros-domain-id", "x-camera-session", "x-camera-publisher-gid",
                   "x-frame-age-seconds", "x-mayday-source-stamp-sec", "x-mayday-source-stamp-nanosec")
        result = {key: headers[key] for key in allowed if key in headers}
        # This measured interval occurs BEFORE selection of the JPEG and is not
        # part of its age. The browser still counts transport/decode afterwards.
        result['x-frame-proxy-preselect-seconds'] = str(preselect_seconds)
        result['x-robot-hostname'] = identity['hostname']
        result['x-frame-proxy-shared-inflight'] = '1' if shared else '0'
        result['x-camera-lidar-publishers-count'] = str(len(graph.get('lidar_publishers',[])))
        if len(graph.get('lidar_publishers',[]))==1:result['x-camera-lidar-publisher-gid']=graph['lidar_publishers'][0]
        return body, result

    def lidar(self, robot):
        started = time.monotonic()
        source = self.source(robot)
        identity, graph = self.provenance(robot, "lidar")
        preselect_seconds = time.monotonic() - started
        data = self.json_get(source["bridge_url"] + "/telemetry/lidar")
        telemetry = data.get("telemetry", {})
        scan = telemetry.get("scan")
        if data.get("ok") is not True or not isinstance(scan, dict):
            raise SensorUnavailable("lidar_unavailable")
        age = telemetry.get("age_seconds")
        fresh = (telemetry.get("available") is True and finite(age) and 0 <= age < 1.5)
        # Never change the scan, select a different robot, or turn it into motion input.
        return {"robot_id": robot, "identity": identity, "isolation_verified": True,
                "publisher_gid": graph["lidar_publishers"][0], "status": "LIVE" if fresh else "STALE",
                "telemetry": telemetry, "visualization_only": True,
                "proxy_preselect_seconds": preselect_seconds,
                "display_rotation_radians": source["lidar_display_rotation_radians"],
                "orientation_verified": source["lidar_orientation_verified"]}

    def status(self, robot):
        started = time.monotonic()
        source = self.source(robot)
        identity, graph = self.provenance(robot)
        preselect_seconds = time.monotonic() - started
        bridge = self.json_get(source["bridge_url"] + "/status")
        controller = bridge.get("guarded_controller") or {}
        source_age = controller.get("effective_age_seconds")
        live = bridge.get("ok") is True and bridge.get("ros_ready") is True
        controller_available = controller.get("available") is True and finite(source_age) and source_age >= 0
        return {"robot_id": robot, "identity": identity, "isolation_verified": True,
                "status": "OFFLINE" if not live else "LIVE" if controller_available else "STALE",
                "controller_available": controller_available,
                "controller_age_seconds": source_age if finite(source_age) else None,
                "proxy_preselect_seconds": preselect_seconds,
                "bridge_state": bridge.get("status"), "motion": bridge.get("motion"),
                "mission_state": "UNKNOWN", "mission_available": False,
                "role": "UNASSIGNED", "graph": graph, "observed_at": time.time()}



FAILURES = (OSError, ValueError, KeyError, TypeError, http.client.HTTPException)


_DIAGNOSTIC_SECRET = re.compile(r"authorization|cookie|password|secret|token|credential|(?:api|ownership)[_-]?key", re.I)


def _diagnostic_text(value):
    # Never include URL credentials/query strings or echoed authentication fields.
    text = str(value)[:4096]
    def url(match):
        parsed = urlparse(match.group(0))
        host = parsed.hostname or ""
        try:
            if parsed.port is not None:
                host += ":" + str(parsed.port)
        except ValueError:
            pass
        return parsed.scheme + "://" + host + parsed.path
    text = re.sub(r"https?://[^\s<>\"']+", url, text)
    text = re.sub(r"(?i)(authorization|proxy-authorization|cookie|set-cookie|password|secret|token|credential|(?:api|ownership)[_-]?key)[\"']?\s*[:=]\s*(?:[\"'][^\"']*[\"']|[^\r\n,;}]+)",
                  r"\1=[REDACTED]", text)
    return re.sub(r"(?i)\b(?:Bearer|Basic)\s+[A-Za-z0-9._~+/=-]+", "[REDACTED]", text)


def _diagnostic_body(raw):
    try:
        value = json.loads(raw.decode("utf-8", errors="replace"))
    except (ValueError, UnicodeError):
        return "[non-JSON error body omitted]" if raw else None
    def clean(value):
        if isinstance(value, dict):
            return {str(k): "[REDACTED]" if _DIAGNOSTIC_SECRET.search(str(k)) else clean(v)
                    for k, v in value.items() if str(k).lower() in
                    {"error", "reason", "message", "detail", "code", "status", "ok", "robot_id", "stage"}
                    or _DIAGNOSTIC_SECRET.search(str(k))}
        if isinstance(value, list):
            return [clean(v) for v in value[:16]]
        return _diagnostic_text(value) if isinstance(value, str) else value
    return clean(value)


def camera_failure_record(exc, robot, diagnostics, request_id):
    """Bounded diagnostic projection; no headers, credentials, retries or new policy."""
    operation = diagnostics.get("operation", "camera_proxy")
    classification = ("downstream_transport" if operation == "downstream_write" else
                      "upstream_http_error" if isinstance(exc, urllib.error.HTTPError) else
                      "transport" if isinstance(exc, (OSError, http.client.HTTPException)) else
                      "provenance_validation" if operation == "camera_provenance_validation" else
                      "frame_validation" if operation == "camera_frame_validation" else "response_validation")
    body = None
    if isinstance(exc, urllib.error.HTTPError):
        try:
            body = _diagnostic_body(exc.read(4096))
        except Exception:
            body = "[error body unavailable]"
    return dict(event="camera_proxy_failure", request_id=request_id, robot_id=robot, method="GET",
                operation=operation, classification=classification, request_path=diagnostics.get("request_path"),
                upstream_url=_diagnostic_text(diagnostics.get("upstream_url", "")),
                upstream_http_status=getattr(exc, "code", diagnostics.get("upstream_http_status")),
                exception_type=type(exc).__name__, exception_message=_diagnostic_text(exc),
                upstream_error_body=body, provenance_cached=diagnostics.get("provenance_cached"),
                transfer={k:diagnostics[k] for k in ('upstream_elapsed_seconds','headers_elapsed_seconds',
                    'body_elapsed_seconds','connection_elapsed_seconds','source_frame_stamp_ns','reported_source_age_seconds') if k in diagnostics})
