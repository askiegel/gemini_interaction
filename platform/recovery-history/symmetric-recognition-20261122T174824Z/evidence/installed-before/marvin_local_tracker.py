"""Bounded local-only Marvin template tracker seeded by a semantic bbox."""
import math


class MarvinLocalTracker:
    """Track a single seeded patch with bounded, normalized template matching."""

    MATCH_METHOD = "TM_CCOEFF_NORMED"
    MIN_MATCH_QUALITY = 0.80
    SEARCH_RADIUS_RATIO = 0.50
    MIN_SEARCH_RADIUS_PIXELS = 16

    def __init__(self, frame, bbox):
        try:
            import cv2
            import numpy as np
        except ImportError as exc:
            raise ValueError("marvin_local_tracker_dependencies_unavailable") from exc
        self._cv2 = cv2
        self._np = np
        self.width = self._valid_dimension(getattr(frame, "width", None))
        self.height = self._valid_dimension(getattr(frame, "height", None))
        self.bbox = self._validate_bbox(bbox, self.width, self.height)
        image = self._decode(frame)
        x1, y1, x2, y2 = self.bbox
        self.template = image[y1:y2, x1:x2].copy()
        if self.template.size == 0 or float(self.template.std()) < 1.0:
            raise ValueError("marvin_local_tracker_seed_invalid")
        self.last_quality = None
        self.last_search_roi = None
        self.last_bbox = None
        self.last_candidate_bbox = None
        self.last_source_frame_stamp_ns = None
        self.last_image_width = self.width
        self.last_image_height = self.height
        self.last_reason = "awaiting_match"
        self._target_seed_bbox = None
        self._matched_scale = 1.0
        self.last_target_bbox = None

    def enable_target_size_tracking(self, bbox):
        """Measure a detector's actual extent, never the padded tracking patch.

        The original image template remains immutable. Each proposed scale
        must match new pixels with the ordinary quality/continuity gates.
        Coverage tiles cannot call this: they do not delimit the target.
        """
        target = self._validate_bbox(bbox, self.width, self.height)
        x1, y1, x2, y2 = self.bbox
        if not (x1 <= target[0] < target[2] <= x2 and y1 <= target[1] < target[3] <= y2):
            raise ValueError("marvin_target_extent_outside_seed")
        self._target_seed_bbox = tuple((target[i] - (x1 if i % 2 == 0 else y1)) for i in range(4))

    def target_size_diagnostics(self):
        return {"target_bbox": dict(self.last_target_bbox) if self.last_target_bbox is not None else None,
                "target_extent_verified": self.last_target_bbox is not None,
                "target_size_source": "opencv_scaled_original_template",
                "matched_scale": self._matched_scale}

    @staticmethod
    def horizontal_error(center_x, image_width):
        """Return the canonical signed pixel offset from image center."""
        return float(center_x) - float(image_width) / 2.0

    def preview_diagnostics(self):
        """Return bounded diagnostics for the most recent update only."""
        bbox = dict(self.last_bbox) if self.last_bbox is not None else None
        quality = (
            self.last_quality
            if self.last_quality is not None and math.isfinite(self.last_quality)
            else None
        )
        center_x = (
            (bbox["x1"] + bbox["x2"]) / 2.0 if bbox is not None else None
        )
        center_y = (
            (bbox["y1"] + bbox["y2"]) / 2.0 if bbox is not None else None
        )
        return {
            "active": True,
            "matched": self.last_reason == "matched",
            "quality": quality,
            "threshold": self.MIN_MATCH_QUALITY,
            "bbox": bbox,
            "center_x": center_x,
            "center_y": center_y,
            "horizontal_error": (
                self.horizontal_error(center_x, self.last_image_width)
                if center_x is not None and self.last_image_width is not None
                else None
            ),
            "image_width": self.last_image_width,
            "image_height": self.last_image_height,
            "source_frame_stamp_ns": self.last_source_frame_stamp_ns,
            "reason": self.last_reason,
        }

    @staticmethod
    def _valid_dimension(value):
        if type(value) is not int or value <= 0:
            raise ValueError("marvin_local_tracker_dimensions_invalid")
        return value

    @staticmethod
    def _validate_bbox(bbox, width, height):
        if not isinstance(bbox, dict) or set(bbox) != {"x1", "y1", "x2", "y2"}:
            raise ValueError("marvin_local_tracker_bbox_invalid")
        values = [bbox[key] for key in ("x1", "y1", "x2", "y2")]
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
            raise ValueError("marvin_local_tracker_bbox_invalid")
        x1, y1, x2, y2 = (int(round(value)) for value in values)
        if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            raise ValueError("marvin_local_tracker_bbox_invalid")
        return x1, y1, x2, y2

    def _decode(self, frame):
        if (
            getattr(frame, "width", None) != self.width
            or getattr(frame, "height", None) != self.height
        ):
            raise ValueError("marvin_local_tracker_dimensions_changed")
        try:
            encoded = self._np.frombuffer(frame.data, dtype=self._np.uint8)
            image = self._cv2.imdecode(encoded, self._cv2.IMREAD_GRAYSCALE)
        except (AttributeError, TypeError, ValueError, self._cv2.error) as exc:
            raise ValueError("marvin_local_tracker_decode_invalid") from exc
        if image is None or image.shape != (self.height, self.width):
            raise ValueError("marvin_local_tracker_decode_invalid")
        return image

    def _search_roi(self):
        x1, y1, _x2, _y2 = self.bbox
        template_height, template_width = self.template.shape
        if self._target_seed_bbox is not None:
            template_width, template_height = _x2 - x1, _y2 - y1
        radius = max(
            self.MIN_SEARCH_RADIUS_PIXELS,
            int(max(template_width, template_height) * self.SEARCH_RADIUS_RATIO),
        )
        min_left = max(0, x1 - radius)
        max_left = min(self.width - template_width, x1 + radius)
        min_top = max(0, y1 - radius)
        max_top = min(self.height - template_height, y1 + radius)
        if min_left > max_left or min_top > max_top:
            raise ValueError("marvin_local_tracker_search_invalid")
        return min_left, min_top, max_left + template_width, max_top + template_height

    def update(self, frame):
        """Return a locally matched bbox, or ``None`` when tracking is lost."""
        self.last_bbox = None
        self.last_candidate_bbox = None
        self.last_search_roi = None
        self.last_target_bbox = None
        self.last_source_frame_stamp_ns = self._valid_source_stamp(
            getattr(frame, "source_frame_stamp_ns", None)
        )
        self.last_image_width = getattr(frame, "width", None)
        self.last_image_height = getattr(frame, "height", None)
        try:
            image = self._decode(frame)
            left, top, right, bottom = self._search_roi()
            roi = image[top:bottom, left:right]
            # Fixed-scale behavior remains the default for legacy/coverage
            # seeds. Target-size tracking tries a bounded set of actual image
            # scales; it never enlarges a box without matching the new pixels.
            scales = ([self._matched_scale * step for step in (1., .975, 1.025, .95, 1.05, 1.075, 1.10)]
                      if self._target_seed_bbox is not None else [1.])
            best = None
            original_h, original_w = self.template.shape
            for scale in scales:
                tw, th = round(original_w * scale), round(original_h * scale)
                if min(tw, th) < (8 if self._target_seed_bbox is not None else 1) or tw > roi.shape[1] or th > roi.shape[0]:
                    continue
                template = (self.template if (tw, th) == (original_w, original_h) else
                    self._cv2.resize(self.template, (tw, th), interpolation=self._cv2.INTER_LINEAR))
                result = self._cv2.matchTemplate(roi, template, self._cv2.TM_CCOEFF_NORMED)
                _, score, _, point = self._cv2.minMaxLoc(result)
                if math.isfinite(score) and (best is None or score > best[0]):
                    best = (score, point, tw, th)
            if best is None:
                raise ValueError("marvin_local_tracker_search_invalid")
            quality, location, template_width, template_height = best
        except (ValueError, self._cv2.error):
            self.last_quality = None
            self.last_reason = "frame_unavailable"
            return None
        self.last_quality = float(quality)
        self.last_search_roi = (left, top, right, bottom)
        x1 = left + int(location[0])
        y1 = top + int(location[1])
        bbox = (x1, y1, x1 + template_width, y1 + template_height)
        # Retain the best candidate for diagnosis even when it cannot supply
        # motion evidence. Matching remains fixed-scale and quality-gated.
        self.last_candidate_bbox = dict(zip(("x1", "y1", "x2", "y2"), bbox))
        if not math.isfinite(self.last_quality) or self.last_quality < self.MIN_MATCH_QUALITY:
            self.last_reason = "below_threshold"
            return None
        try:
            self.bbox = self._validate_bbox(
                dict(zip(("x1", "y1", "x2", "y2"), bbox)),
                self.width, self.height,
            )
        except ValueError:
            self.last_reason = "invalid_bbox"
            return None
        self.last_bbox = dict(
            x1=x1, y1=y1, x2=x1 + template_width, y2=y1 + template_height
        )
        self.last_reason = "matched"
        if self._target_seed_bbox is not None:
            sx = template_width / self.template.shape[1]
            sy = template_height / self.template.shape[0]
            self._matched_scale = (sx + sy) / 2
            target = {key: (x1 if i % 2 == 0 else y1) + offset * (sx if i % 2 == 0 else sy)
                      for i, (key, offset) in enumerate(zip(("x1", "y1", "x2", "y2"), self._target_seed_bbox))}
            self.last_target_bbox = target
        return dict(x1=x1, y1=y1, x2=x1 + template_width, y2=y1 + template_height)

    @staticmethod
    def _valid_source_stamp(value):
        if type(value) is int and value >= 0:
            return value
        return None
