from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

import copy
import fcntl
import json
import os
import tempfile
import threading


WORLD_MODEL_FILE = "world_model_state.json"


def now_iso():
    return datetime.utcnow().isoformat() + "Z"


def _cooperative_history_event(event):
    """Keep current cooperative state authoritative; bound duplicate history.

    Repeated native/camera/STOP snapshots belong to current state and the
    existing mission evidence ledger, not every robot_state_updated event.
    Normalize legacy history too, so a prior large event cannot stall renewal.
    """
    if not isinstance(event, dict) or event.get("type") != "robot_state_updated":
        return event
    data = event.get("data")
    if not isinstance(data, dict) or not isinstance(data.get("updates"), dict):
        return event
    updates = data["updates"]
    state = updates.get("cooperative_find_marvin")
    if not isinstance(state, dict) or state.get("history_summary") is True:
        return event
    def fields(value, keys):
        if not isinstance(value, dict):
            return {}
        return {k: (v[:256] if isinstance(v, str) else v)
                for k in keys if k in value
                and (v := value[k]) is not None and type(v) in (bool, int, float, str)}
    summary = fields(state, ("parent_mission_id", "generation", "state", "coordination_mode",
        "leader", "follower", "reason", "follower_homing_enabled"))
    summary["history_summary"] = True  # Never a full STOP/arrival certificate.
    results = state.get("results") if isinstance(state.get("results"), dict) else {}
    summary["results"] = {robot: fields(results.get(robot),
        ("mission_id", "state", "ok", "reason", "completion_kind", "actions_executed"))
        for robot in ("mayday", "jackie")}
    audio = state.get("acoustic") if isinstance(state.get("acoustic"), dict) else {}
    summary["acoustic"] = fields(audio, ("request_id", "status", "reason", "beacon_playback_verified"))
    summary["acoustic"]["beacon"] = fields(audio.get("beacon"),
        ("status", "reason", "playback_confirmed", "audibility_verified"))
    diagnostics = state.get("control_diagnostics") if isinstance(state.get("control_diagnostics"), dict) else {}
    summary["first_failures"] = {}
    for key in ("first_cooperative_cancellation", "first_cooperative_stop_failure",
                "first_acoustic_permit_failure", "first_camera_timeout"):
        failure = diagnostics.get(key) or {}
        if not isinstance(failure, dict):
            continue
        metadata = failure.get("metadata") if isinstance(failure.get("metadata"), dict) else {}
        retained = fields(metadata, ("event_id", "utc", "monotonic_seconds", "component",
            "caller", "reason_code", "requested_action", "robot_scope", "failed_predicate"))
        retained["detail"] = fields(metadata.get("detail"),
            ("failed_predicate", "accepted", "outcome", "auth_age_seconds", "exception_type"))
        if failure:
            summary["first_failures"][key] = dict(kind=failure.get("kind"), metadata=retained)
    return dict(event, data=dict(data, updates=dict(updates, cooperative_find_marvin=summary)))


@dataclass
class EntityObservation:
    timestamp: str
    source: str
    confidence: float
    location: Optional[Dict[str, Any]] = None
    attributes: Dict[str, Any] = field(default_factory=dict)


@dataclass
class WorldEntity:
    entity_id: str
    label: str
    entity_type: str
    first_seen: str
    last_seen: str
    confidence: float
    attributes: Dict[str, Any] = field(default_factory=dict)
    history: List[EntityObservation] = field(default_factory=list)

    def to_dict(self):
        data = asdict(self)
        data["history"] = [
            asdict(observation)
            for observation in self.history
        ]
        return data

    @staticmethod
    def from_dict(data):
        entity = WorldEntity(
            entity_id=data["entity_id"],
            label=data["label"],
            entity_type=data.get("entity_type", "unknown"),
            first_seen=data["first_seen"],
            last_seen=data["last_seen"],
            confidence=data.get("confidence", 0.0),
            attributes=data.get("attributes", {}),
            history=[],
        )

        for item in data.get("history", []):
            entity.history.append(
                EntityObservation(**item)
            )

        return entity


class WorldModel:
    """
    Persistent shared World Model.

    Multiple processes may safely use separate WorldModel instances that point
    to the same storage file.

    Persistence guarantees:

        - Cross-process advisory file locking
        - Atomic JSON replacement
        - Top-level dirty-field merging
        - Entity-level merging
        - Pending-event merging
        - No partially written JSON files

    The World Model remains the single source of truth.
    """

    def __init__(self, storage_path: str = WORLD_MODEL_FILE):
        self.storage_path = str(storage_path)
        self.lock_path = f"{self.storage_path}.lock"

        self._thread_lock = threading.RLock()
        self._lidar_lock = threading.Lock()
        self._lidar_obstacles = None
        self._pending_events: List[Dict[str, Any]] = []

        self.robot_state = self._default_robot_state()
        self.environment: Dict[str, Any] = {}
        self.entities: Dict[str, WorldEntity] = {}
        self.recent_events: List[Dict[str, Any]] = []

        self._synced_robot_state: Dict[str, Any] = {}
        self._synced_environment: Dict[str, Any] = {}
        self._synced_entities: Dict[str, Dict[str, Any]] = {}

        self.load()

    @staticmethod
    def _default_robot_state():
        return {
            "battery": None,
            "mission": None,
            "navigation_state": "UNKNOWN",
            "updated_at": now_iso(),
        }

    def set_robot_state(self, key: str, value: Any):
        with self._thread_lock:
            self.robot_state[key] = value
            self.robot_state["updated_at"] = now_iso()

            self.add_event(
                "robot_state_updated",
                {
                    "key": key,
                    "value": value,
                },
            )

            self.save()

    def add_event(
        self,
        event_type: str,
        data: Dict[str, Any],
    ):
        event = {
            "timestamp": now_iso(),
            "type": event_type,
            "data": data,
        }

        event = _cooperative_history_event(event)
        with self._thread_lock:
            self.recent_events.append(event)
            self.recent_events = self.recent_events[-100:]
            self._pending_events.append(event)

        return event

    def update_entity(
        self,
        entity_id: str,
        label: str,
        entity_type: str = "object",
        confidence: float = 0.0,
        source: str = "unknown",
        location: Optional[Dict[str, Any]] = None,
        attributes: Optional[Dict[str, Any]] = None,
    ):
        attributes = attributes or {}
        timestamp = now_iso()

        observation = EntityObservation(
            timestamp=timestamp,
            source=source,
            confidence=confidence,
            location=location,
            attributes=attributes,
        )

        with self._thread_lock:
            if entity_id not in self.entities:
                self.entities[entity_id] = WorldEntity(
                    entity_id=entity_id,
                    label=label,
                    entity_type=entity_type,
                    first_seen=timestamp,
                    last_seen=timestamp,
                    confidence=confidence,
                    attributes=attributes,
                    history=[observation],
                )

                self.add_event(
                    "entity_created",
                    {
                        "entity_id": entity_id,
                        "label": label,
                        "entity_type": entity_type,
                    },
                )

            else:
                entity = self.entities[entity_id]
                entity.label = label
                entity.entity_type = entity_type
                entity.last_seen = timestamp
                entity.confidence = confidence
                entity.attributes.update(attributes)
                entity.history.append(observation)
                entity.history = entity.history[-50:]

                self.add_event(
                    "entity_updated",
                    {
                        "entity_id": entity_id,
                        "label": label,
                        "confidence": confidence,
                    },
                )

            self.save()

    def enrich_latest_entity_observation(
        self,
        entity_id: str,
        attributes: Dict[str, Any],
    ) -> bool:
        """
        Enrich an entity and its latest observation without adding another
        observation to history.

        This is used when deterministic processing later in the same perception
        frame adds information, such as persistent person identity, to an
        observation already registered by the Entity Registry.
        """
        updates = dict(attributes or {})

        if not updates:
            return False

        with self._thread_lock:
            entity = self.entities.get(entity_id)

            if entity is None:
                return False

            entity.attributes.update(updates)

            if entity.history:
                entity.history[-1].attributes.update(
                    updates
                )

            self.save()

        return True

    def get_entity(
        self,
        entity_id: str,
    ) -> Optional[WorldEntity]:
        return self.entities.get(entity_id)

    def get_entities(self) -> List[Dict[str, Any]]:
        return [
            entity.to_dict()
            for entity in self.entities.values()
        ]

    def get_recent_events(self) -> List[Dict[str, Any]]:
        return list(self.recent_events)

    def get_context(self) -> Dict[str, Any]:
        return {
            "robot_state": dict(self.robot_state),
            "environment": copy.deepcopy(self.environment),
            "entities": self.get_entities(),
            "recent_events": list(self.recent_events),
        }

    def update_robot_state(self, **updates):
        """
        Update multiple robot-state fields and persist them safely.
        """
        if not updates:
            return self.robot_state

        with self._thread_lock:
            self.robot_state.update(updates)
            self.robot_state["updated_at"] = now_iso()

            self.add_event(
                "robot_state_updated",
                {
                    "updates": updates,
                },
            )

            self.save()

            return self.robot_state

    def publish_lidar_obstacles(self, state):
        """Publish the producer's transient, authoritative safety snapshot."""
        with self._lidar_lock:
            self._lidar_obstacles = copy.deepcopy(state)

    def get_lidar_obstacles(self, *, expected_session, now=None):
        """Read the transient safety snapshot without persistence I/O."""
        from lidar_perception import read_lidar_state, unavailable_state

        try:
            with self._lidar_lock:
                state = copy.deepcopy(self._lidar_obstacles)
        except Exception:
            return unavailable_state("world_model_read_error")
        return read_lidar_state(state, expected_session=expected_session, now=now)

    def update_from_detections(
        self,
        detections,
        source="vision",
    ):
        updated_entity_ids = []

        for index, detection in enumerate(detections):
            label = str(
                detection.get("label", "unknown")
            ).strip().lower()

            entity_id = detection.get("entity_id")

            if not entity_id:
                entity_id = f"{label}-{index + 1:03d}"

            entity_type = detection.get("entity_type")

            if not entity_type:
                entity_type = (
                    "human"
                    if label == "person"
                    else "object"
                )

            location = detection.get("location")

            if location is None:
                location = {
                    key: detection[key]
                    for key in (
                        "cx",
                        "cy",
                        "center_x",
                        "center_y",
                        "distance_m",
                        "position",
                    )
                    if key in detection
                }

            attributes = dict(
                detection.get("attributes", {})
            )

            for key in (
                "distance_m",
                "position",
                "tracking",
                "bbox",
                "reid",
                "image_width",
                "image_height",
            ):
                if key in detection:
                    attributes[key] = detection[key]

            self.update_entity(
                entity_id=entity_id,
                label=label,
                entity_type=entity_type,
                confidence=float(
                    detection.get("confidence", 0.0)
                ),
                source=source,
                location=location or None,
                attributes=attributes,
            )

            updated_entity_ids.append(entity_id)

        return updated_entity_ids

    def snapshot(self) -> Dict[str, Any]:
        robot = dict(self.robot_state)

        if "battery_percent" not in robot:
            robot["battery_percent"] = robot.get("battery")

        robot.setdefault("name", "Mini Pupper 2")
        robot.setdefault("mission", None)
        robot.setdefault(
            "navigation_state",
            "UNKNOWN",
        )
        robot.setdefault("front_clear", None)
        robot.setdefault("nearest_obstacle_m", None)

        entities = []

        for entity in self.entities.values():
            data = entity.to_dict()
            location = {}

            if entity.history:
                location = (
                    entity.history[-1].location
                    or {}
                )

            attributes = entity.attributes or {}

            data["distance_m"] = attributes.get(
                "distance_m",
                location.get("distance_m"),
            )

            data["position"] = attributes.get(
                "position",
                location.get("position"),
            )

            data["tracking"] = attributes.get(
                "tracking",
                False,
            )

            entities.append(data)

        return {
            "robot": robot,
            "environment": copy.deepcopy(
                self.environment
            ),
            "entities": entities,
            "recent_events": list(
                self.recent_events
            ),
        }

    @staticmethod
    def _normalize_entity_label(value: Any) -> str:
        """
        Normalize spoken targets and World Model labels consistently.
        """
        label = str(value or "").strip().lower()
        label = label.replace("_", " ").replace("-", " ")
        label = " ".join(label.split())

        aliases = {
            "back pack": "backpack",
            "rucksack": "backpack",
            "human": "person",
        }

        return aliases.get(label, label)

    @staticmethod
    def _timestamp_age_seconds(timestamp: Optional[str]):
        """
        Return the age of an ISO timestamp, or None when it cannot be parsed.
        """
        if not timestamp:
            return None

        try:
            parsed = datetime.fromisoformat(
                str(timestamp).replace("Z", "+00:00")
            )

            current = datetime.now(
                parsed.tzinfo
            )

            return max(
                0.0,
                (current - parsed).total_seconds(),
            )

        except (TypeError, ValueError):
            return None

    @staticmethod
    def _normalize_bbox_value(value):
        """
        Convert common bounding-box formats to x1/y1/x2/y2.
        """
        if isinstance(value, dict):
            x1 = value.get("x1", value.get("left"))
            y1 = value.get("y1", value.get("top"))
            x2 = value.get("x2", value.get("right"))
            y2 = value.get("y2", value.get("bottom"))

            if None not in (x1, y1, x2, y2):
                return {
                    "x1": float(x1),
                    "y1": float(y1),
                    "x2": float(x2),
                    "y2": float(y2),
                }

        if (
            isinstance(value, (list, tuple))
            and len(value) >= 4
        ):
            return {
                "x1": float(value[0]),
                "y1": float(value[1]),
                "x2": float(value[2]),
                "y2": float(value[3]),
            }

        return None

    def find_latest_entity_by_label(
        self,
        label: str,
        max_age_seconds: Optional[float] = None,
        refresh: bool = True,
    ) -> Dict[str, Any]:
        """
        Return the newest World Model observation matching a target label.

        When refresh=True, the latest shared on-disk World Model is loaded
        before the query. This allows the cognitive runtime to consume
        observations written by the independent Vision Service process.

        A stale observation is returned with found=False so robot behavior
        never moves using outdated perception data.
        """
        normalized_label = self._normalize_entity_label(
            label
        )

        if not normalized_label:
            return {
                "found": False,
                "target": normalized_label,
                "reason": "Target label is empty.",
            }

        if refresh:
            self.reload()

        candidates = [
            entity
            for entity in self.entities.values()
            if self._normalize_entity_label(
                entity.label
            ) == normalized_label
        ]

        if not candidates:
            return {
                "found": False,
                "target": normalized_label,
                "stale": False,
                "reason": (
                    f"No World Model entity matches "
                    f"'{normalized_label}'."
                ),
            }

        entity = max(
            candidates,
            key=lambda item: item.last_seen,
        )

        age_seconds = self._timestamp_age_seconds(
            entity.last_seen
        )

        latest_observation = (
            entity.history[-1]
            if entity.history
            else None
        )

        location = (
            copy.deepcopy(
                latest_observation.location
            )
            if (
                latest_observation is not None
                and latest_observation.location
            )
            else {}
        )

        attributes = copy.deepcopy(
            entity.attributes or {}
        )

        if (
            latest_observation is not None
            and latest_observation.attributes
        ):
            attributes.update(
                copy.deepcopy(
                    latest_observation.attributes
                )
            )

        raw_detection = attributes.get(
            "raw_detection",
            {},
        )

        if not isinstance(raw_detection, dict):
            raw_detection = {}

        bbox = self._normalize_bbox_value(
            attributes.get("bbox")
            or raw_detection.get("bbox")
        )

        cx = (
            location.get("cx")
            or location.get("center_x")
            or attributes.get("cx")
            or attributes.get("center_x")
            or raw_detection.get("cx")
            or raw_detection.get("center_x")
        )

        cy = (
            location.get("cy")
            or location.get("center_y")
            or attributes.get("cy")
            or attributes.get("center_y")
            or raw_detection.get("cy")
            or raw_detection.get("center_y")
        )

        area = (
            location.get("area")
            or attributes.get("area")
            or raw_detection.get("area")
        )

        if bbox is not None:
            width = max(
                0.0,
                bbox["x2"] - bbox["x1"],
            )

            height = max(
                0.0,
                bbox["y2"] - bbox["y1"],
            )

            if cx is None:
                cx = bbox["x1"] + width / 2.0

            if cy is None:
                cy = bbox["y1"] + height / 2.0

            if area is None:
                area = width * height

        image_width = (
            attributes.get("image_width")
            or raw_detection.get("image_width")
            or raw_detection.get("frame_width")
            or raw_detection.get("width")
        )

        image_height = (
            attributes.get("image_height")
            or raw_detection.get("image_height")
            or raw_detection.get("frame_height")
            or raw_detection.get("height")
        )

        stale = (
            max_age_seconds is not None
            and (
                age_seconds is None
                or age_seconds > float(
                    max_age_seconds
                )
            )
        )

        result = {
            "found": not stale,
            "target": normalized_label,
            "stale": stale,
            "entity_id": entity.entity_id,
            "label": entity.label,
            "entity_type": entity.entity_type,
            "confidence": float(
                entity.confidence
            ),
            "first_seen": entity.first_seen,
            "last_seen": entity.last_seen,
            "age_seconds": age_seconds,
            "cx": (
                float(cx)
                if cx is not None
                else None
            ),
            "cy": (
                float(cy)
                if cy is not None
                else None
            ),
            "area": (
                float(area)
                if area is not None
                else None
            ),
            "bbox": bbox,
            "image_width": (
                float(image_width)
                if image_width is not None
                else None
            ),
            "image_height": (
                float(image_height)
                if image_height is not None
                else None
            ),
            "location": location,
            "attributes": attributes,
            "identity_id": attributes.get(
                "identity_id"
            ),
            "identity_status": attributes.get(
                "identity_status"
            ),
            "identity_match_score": attributes.get(
                "identity_match_score"
            ),
            "identity_ambiguous": bool(
                attributes.get(
                    "identity_ambiguous",
                    False,
                )
            ),
            "identity_diagnostics": attributes.get(
                "identity_diagnostics"
            ),
        }

        if stale:
            result["reason"] = (
                f"Latest '{normalized_label}' observation "
                f"is stale."
            )
        else:
            result["reason"] = (
                f"Latest '{normalized_label}' observation "
                f"loaded from the World Model."
            )

        return result

    def save(self):
        """
        Merge this process's changed fields into the shared World Model.

        The merge and atomic file replacement occur while holding an exclusive
        cross-process lock.
        """
        with self._thread_lock:
            storage_path = Path(self.storage_path)
            storage_path.parent.mkdir(
                parents=True,
                exist_ok=True,
            )

            changed_robot_keys = self._changed_keys(
                self.robot_state,
                self._synced_robot_state,
            )

            changed_environment_keys = self._changed_keys(
                self.environment,
                self._synced_environment,
            )

            current_entities = self._serialize_entities()

            changed_entity_ids = {
                entity_id
                for entity_id, entity_data
                in current_entities.items()
                if (
                    self._synced_entities.get(entity_id)
                    != entity_data
                )
            }

            with self._open_lock_file() as lock_file:
                fcntl.flock(
                    lock_file.fileno(),
                    fcntl.LOCK_EX,
                )

                try:
                    disk_data = self._read_data_unlocked()

                    merged_robot_state = self._default_robot_state()
                    merged_robot_state.update(
                        disk_data.get(
                            "robot_state",
                            {},
                        )
                    )
                    merged_robot_state.pop("lidar_obstacles", None)

                    for key in changed_robot_keys:
                        merged_robot_state[key] = copy.deepcopy(
                            self.robot_state[key]
                        )

                    merged_environment = copy.deepcopy(
                        disk_data.get(
                            "environment",
                            {},
                        )
                    )

                    for key in changed_environment_keys:
                        merged_environment[key] = copy.deepcopy(
                            self.environment[key]
                        )

                    merged_entities = copy.deepcopy(
                        disk_data.get(
                            "entities",
                            {},
                        )
                    )

                    for entity_id in changed_entity_ids:
                        merged_entities[entity_id] = copy.deepcopy(
                            current_entities[entity_id]
                        )

                    disk_events = list(
                        disk_data.get(
                            "recent_events",
                            [],
                        )
                    )

                    merged_events = [_cooperative_history_event(event) for event in (
                        disk_events + self._pending_events
                    )[-100:]]

                    merged_data = {
                        "robot_state": merged_robot_state,
                        "environment": merged_environment,
                        "entities": merged_entities,
                        "recent_events": merged_events,
                    }

                    self._atomic_write_unlocked(
                        merged_data
                    )

                    self._apply_loaded_data(
                        merged_data
                    )

                    self._pending_events = []
                    self._capture_synced_state()

                finally:
                    fcntl.flock(
                        lock_file.fileno(),
                        fcntl.LOCK_UN,
                    )

    def load(self):
        """
        Load a consistent snapshot while holding a shared cross-process lock.
        """
        with self._thread_lock:
            storage_path = Path(self.storage_path)
            storage_path.parent.mkdir(
                parents=True,
                exist_ok=True,
            )

            with self._open_lock_file() as lock_file:
                fcntl.flock(
                    lock_file.fileno(),
                    fcntl.LOCK_SH,
                )

                try:
                    data = self._read_data_unlocked()
                    self._apply_loaded_data(data)
                    self._pending_events = []
                    self._capture_synced_state()

                finally:
                    fcntl.flock(
                        lock_file.fileno(),
                        fcntl.LOCK_UN,
                    )

    def find_latest_entity_by_identity(
        self,
        identity_id: str,
        max_age_seconds: Optional[float] = None,
        refresh: bool = True,
    ) -> Dict[str, Any]:
        """
        Return the newest World Model entity assigned to an identity.

        identity_id is persistent across transient detector or World Model
        entity IDs. When multiple entities contain the same identity_id, the
        entity with the newest last_seen timestamp is selected.

        When refresh=True, the latest shared on-disk World Model is loaded
        before the query.

        A stale observation is returned with found=False so robot behavior
        never moves using outdated perception data.
        """
        normalized_identity_id = str(
            identity_id or ""
        ).strip()

        if not normalized_identity_id:
            return {
                "found": False,
                "target": None,
                "identity_id": None,
                "reason": "Identity ID is empty.",
            }

        if refresh:
            self.reload()

        candidates = []

        for entity in self.entities.values():
            latest_observation = (
                entity.history[-1]
                if entity.history
                else None
            )

            entity_attributes = dict(
                entity.attributes or {}
            )

            observation_attributes = dict(
                getattr(
                    latest_observation,
                    "attributes",
                    None,
                )
                or {}
            )

            candidate_identity_id = str(
                observation_attributes.get(
                    "identity_id",
                    entity_attributes.get("identity_id"),
                )
                or ""
            ).strip()

            if candidate_identity_id == normalized_identity_id:
                candidates.append(entity)

        if not candidates:
            return {
                "found": False,
                "target": None,
                "identity_id": normalized_identity_id,
                "stale": False,
                "reason": (
                    "No World Model entity matches identity "
                    f"'{normalized_identity_id}'."
                ),
            }

        entity = max(
            candidates,
            key=lambda item: item.last_seen,
        )

        latest_observation = (
            entity.history[-1]
            if entity.history
            else None
        )

        location = dict(
            getattr(
                latest_observation,
                "location",
                None,
            )
            or {}
        )

        entity_attributes = dict(
            entity.attributes or {}
        )

        observation_attributes = dict(
            getattr(
                latest_observation,
                "attributes",
                None,
            )
            or {}
        )

        attributes = {
            **entity_attributes,
            **observation_attributes,
        }

        age_seconds = self._timestamp_age_seconds(
            entity.last_seen
        )

        stale = (
            max_age_seconds is not None
            and age_seconds is not None
            and age_seconds > float(max_age_seconds)
        )

        bbox = self._normalize_bbox_value(
            attributes.get("bbox")
        )

        cx = location.get(
            "cx",
            location.get("center_x"),
        )

        cy = location.get(
            "cy",
            location.get("center_y"),
        )

        area = attributes.get("area")

        if area is None and bbox is not None:
            area = max(
                0.0,
                bbox["x2"] - bbox["x1"],
            ) * max(
                0.0,
                bbox["y2"] - bbox["y1"],
            )

        result = {
            "found": not stale,
            "stale": stale,
            "target": self._normalize_entity_label(
                entity.label
            ),
            "entity_id": entity.entity_id,
            "identity_id": attributes.get(
                "identity_id",
                normalized_identity_id,
            ),
            "label": entity.label,
            "confidence": float(
                entity.confidence or 0.0
            ),
            "cx": (
                float(cx)
                if cx is not None
                else None
            ),
            "cy": (
                float(cy)
                if cy is not None
                else None
            ),
            "area": (
                float(area)
                if area is not None
                else None
            ),
            "bbox": bbox,
            "image_width": attributes.get(
                "image_width"
            ),
            "image_height": attributes.get(
                "image_height"
            ),
            "last_seen": entity.last_seen,
            "detection_age_ms": (
                int(round(age_seconds * 1000.0))
                if age_seconds is not None
                else None
            ),
            "identity_match_score": attributes.get(
                "identity_match_score"
            ),
            "identity_status": attributes.get(
                "identity_status"
            ),
            "identity_ambiguous": bool(
                attributes.get(
                    "identity_ambiguous",
                    False,
                )
            ),
            "identity_diagnostics": attributes.get(
                "identity_diagnostics"
            ),
        }

        if stale:
            result["reason"] = (
                "The newest World Model entity for identity "
                f"'{normalized_identity_id}' is stale."
            )

        return result

    def reload(self):
        """
        Refresh this instance from the shared persistent World Model.
        """
        self.load()
        return self.get_context()

    def _open_lock_file(self):
        lock_path = Path(self.lock_path)
        lock_path.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        return open(
            lock_path,
            "a+",
            encoding="utf-8",
        )

    def _read_data_unlocked(self):
        storage_path = Path(self.storage_path)

        if not storage_path.exists():
            return {}

        raw_text = storage_path.read_text(
            encoding="utf-8"
        ).strip()

        if not raw_text:
            return {}

        data = json.loads(raw_text)

        if not isinstance(data, dict):
            raise ValueError(
                "World Model storage must contain a JSON object."
            )

        return data

    def _atomic_write_unlocked(
        self,
        data: Dict[str, Any],
    ):
        storage_path = Path(self.storage_path)
        storage_path.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        temporary_path = None

        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                dir=str(storage_path.parent),
                prefix=f".{storage_path.name}.",
                suffix=".tmp",
                delete=False,
            ) as temporary_file:
                temporary_path = Path(
                    temporary_file.name
                )

                # Encode once with the C JSON encoder; keep the same synchronous
                # flush/fsync/atomic-replace barrier and all persisted values.
                temporary_file.write(json.dumps(data, separators=(",", ":")))

                temporary_file.flush()
                os.fsync(
                    temporary_file.fileno()
                )

            os.replace(
                temporary_path,
                storage_path,
            )

        finally:
            if (
                temporary_path is not None
                and temporary_path.exists()
            ):
                temporary_path.unlink()

    def _apply_loaded_data(
        self,
        data: Dict[str, Any],
    ):
        robot_state = self._default_robot_state()
        robot_state.update(
            data.get(
                "robot_state",
                {},
            )
        )

        self.robot_state = robot_state
        self.robot_state.pop("lidar_obstacles", None)
        self.environment = copy.deepcopy(
            data.get(
                "environment",
                {},
            )
        )

        self.recent_events = [_cooperative_history_event(event) for event in
            data.get("recent_events", [])[-100:]]

        self.entities = {
            entity_id: WorldEntity.from_dict(
                entity_data
            )
            for entity_id, entity_data
            in data.get(
                "entities",
                {},
            ).items()
        }

    def _capture_synced_state(self):
        self._synced_robot_state = copy.deepcopy(
            self.robot_state
        )

        self._synced_environment = copy.deepcopy(
            self.environment
        )

        self._synced_entities = copy.deepcopy(
            self._serialize_entities()
        )

    def _serialize_entities(self):
        return {
            entity_id: entity.to_dict()
            for entity_id, entity
            in self.entities.items()
        }

    @staticmethod
    def _changed_keys(
        current: Dict[str, Any],
        synced: Dict[str, Any],
    ):
        return {
            key
            for key, value in current.items()
            if synced.get(key) != value
        }
