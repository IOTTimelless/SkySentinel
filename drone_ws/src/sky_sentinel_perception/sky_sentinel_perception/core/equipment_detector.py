"""Pure visual equipment detector for industrial valves, pressure gauges, and electrical cabinets.

Strictly GT-free: consumes only BGR camera frames and PerceptionConfig.
"""
import math
from typing import List, Optional, Tuple

import cv2
import numpy as np

from sky_sentinel_perception.core.models import Detection, PerceptionConfig


def _hsv_masks(bgr: np.ndarray) -> dict:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    orange = cv2.inRange(hsv, (5, 115, 95), (23, 255, 255))
    red1 = cv2.inRange(hsv, (0, 130, 90), (8, 255, 255))
    red2 = cv2.inRange(hsv, (168, 130, 90), (180, 255, 255))
    red = cv2.bitwise_or(red1, red2)
    green = cv2.inRange(hsv, (42, 110, 90), (88, 255, 255))
    white = cv2.inRange(hsv, (0, 0, 125), (180, 48, 255))
    leak_blue = cv2.inRange(hsv, (86, 130, 120), (116, 255, 255))
    return {
        'hsv': hsv,
        'orange': orange,
        'red': red,
        'green': green,
        'white': white,
        'leak_blue': leak_blue,
    }


def _clamp_bbox(x: int, y: int, w: int, h: int, img_w: int, img_h: int) -> Tuple[int, int, int, int]:
    x0 = max(0, min(img_w - 1, x))
    y0 = max(0, min(img_h - 1, y))
    x1 = max(x0 + 1, min(img_w, x + w))
    y1 = max(y0 + 1, min(img_h, y + h))
    return (x0, y0, x1 - x0, y1 - y0)


class EquipmentDetector:
    """Multi-cue visual equipment detector for industrial tunnel assets."""

    def __init__(self, config: PerceptionConfig) -> None:
        self.cfg = config

    def detect(self, bgr: np.ndarray) -> List[Detection]:
        h, w = bgr.shape[:2]
        masks = _hsv_masks(bgr)
        candidates: List[Detection] = []

        valve_det = self._detect_valve(masks, w, h)
        if valve_det is not None:
            candidates.append(valve_det)

        gauge_det = self._detect_gauge(masks, w, h)
        if gauge_det is not None:
            candidates.append(gauge_det)

        cabinet_det = self._detect_cabinet(masks, w, h, has_valve=valve_det is not None, has_gauge=gauge_det is not None)
        if cabinet_det is not None:
            candidates.append(cabinet_det)

        candidates.sort(key=lambda d: d.confidence, reverse=True)
        return [c for c in candidates if c.confidence >= self.cfg.min_detection_confidence]

    def _detect_valve(self, masks: dict, img_w: int, img_h: int) -> Optional[Detection]:
        # Orange valve handwheel forms a compact ring/cluster of segments.
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
        closed = cv2.morphologyEx(masks['orange'], cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = 0.0
        for cnt in contours:
            x, y, bw, bh = cv2.boundingRect(cnt)
            if bw < 28 or bh < 28:
                continue
            roi_orange = int((masks['orange'][y:y + bh, x:x + bw] > 0).sum())
            if roi_orange < self.cfg.valve_min_orange_pixels:
                continue
            aspect = min(bw, bh) / max(bw, bh)
            # Valve handwheel is roughly circular (viewed front or oblique: aspect >= 0.55)
            if aspect < 0.55:
                continue
            # Handwheel is a hollow ring, whereas orange barriers/toolboxes are solid rectangles.
            fill = roi_orange / float(max(1, bw * bh))
            if fill < 0.06 or fill > 0.52:
                continue
            # Verify hollow center (hub/spokes occupy small fraction of center core)
            cx0, cx1 = x + int(bw * 0.35), x + int(bw * 0.65)
            cy0, cy1 = y + int(bh * 0.35), y + int(bh * 0.65)
            core = masks['orange'][cy0:cy1, cx0:cx1]
            if core.size > 0 and float((core > 0).mean()) > 0.45:
                continue
            # Prefer central-ish, larger handwheels
            size_score = min(1.0, roi_orange / 5000.0)
            score = 0.55 + 0.30 * size_score + 0.15 * min(1.0, aspect / 0.75)
            if score > best_score:
                best_score = score
                # Expand slightly to include valve body & leak region beneath wheel
                exp_x = int(x - 0.35 * bw)
                exp_y = int(y - 0.25 * bh)
                exp_w = int(bw * 1.70)
                exp_h = int(bh * 1.95)
                best = Detection(
                    device_type='valve',
                    confidence=min(0.98, round(score, 3)),
                    bbox=_clamp_bbox(exp_x, exp_y, exp_w, exp_h, img_w, img_h),
                    evidence=f'orange_handwheel_px={roi_orange}, aspect={aspect:.2f}, fill={fill:.2f}',
                    aux={'wheel_bbox': (x, y, bw, bh), 'orange_px': roi_orange},
                )
        return best

    def _detect_gauge(self, masks: dict, img_w: int, img_h: int) -> Optional[Detection]:
        # Pressure gauge has a bright circular low-saturation dial containing a red needle.
        # Use distance transform on closed bright-low-sat blobs so an attached bright support
        # post never distorts the circular dial center or radius.
        dial_seed = cv2.bitwise_or(masks['white'], masks['red'])
        kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
        kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        dial_mask = cv2.morphologyEx(dial_seed, cv2.MORPH_CLOSE, kernel_close)
        dial_mask = cv2.morphologyEx(dial_mask, cv2.MORPH_OPEN, kernel_open)
        contours, _ = cv2.findContours(dial_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = 0.0
        for cnt in contours:
            if cv2.contourArea(cnt) < 900:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            blob = np.zeros((bh, bw), dtype=np.uint8)
            cv2.drawContours(blob, [cnt], -1, 255, thickness=-1, offset=(-x, -y))
            dist = cv2.distanceTransform(blob, cv2.DIST_L2, 5)
            _, max_val, _, max_loc = cv2.minMaxLoc(dist)
            radius = float(max_val)
            if radius < 22.0 or radius > 240.0:
                continue
            cx = float(x + max_loc[0])
            cy = float(y + max_loc[1])

            rx0 = max(0, int(cx - radius))
            ry0 = max(0, int(cy - radius))
            rx1 = min(img_w, int(cx + radius) + 1)
            ry1 = min(img_h, int(cy + radius) + 1)
            if rx1 <= rx0 or ry1 <= ry0:
                continue

            yy, xx = np.ogrid[ry0:ry1, rx0:rx1]
            inside = ((xx - cx) ** 2 + (yy - cy) ** 2) <= (radius * 0.96) ** 2
            inside_cnt = max(1, int(inside.sum()))
            white_inside = int(((masks['white'][ry0:ry1, rx0:rx1] > 0) & inside).sum())
            red_inside = int(((masks['red'][ry0:ry1, rx0:rx1] > 0) & inside).sum())
            white_ratio = white_inside / float(inside_cnt)
            if white_ratio < 0.45 or red_inside < 20:
                continue

            # A true circular dial is bounded by a darker metallic bezel/background, whereas
            # a large rectangular steel cabinet inner panel stays bright outside radius R.
            ox0 = max(0, int(cx - radius * 1.40))
            oy0 = max(0, int(cy - radius * 1.40))
            ox1 = min(img_w, int(cx + radius * 1.40) + 1)
            oy1 = min(img_h, int(cy + radius * 1.40) + 1)
            oyy, oxx = np.ogrid[oy0:oy1, ox0:ox1]
            odist2 = (oxx - cx) ** 2 + (oyy - cy) ** 2
            outer_ring = (odist2 >= (radius * 1.12) ** 2) & (odist2 <= (radius * 1.38) ** 2)
            outer_cnt = max(1, int(outer_ring.sum()))
            outer_white = int(((masks['white'][oy0:oy1, ox0:ox1] > 0) & outer_ring).sum())
            outer_white_ratio = outer_white / float(outer_cnt)
            if outer_white_ratio > 0.35:
                continue

            # Exclude cabinet interiors that expose cyan/orange inner buttons near red button
            inner_cyan = int(((masks['leak_blue'][ry0:ry1, rx0:rx1] > 0) & inside).sum())
            if inner_cyan > 35:
                continue

            # In a gauge view, the red needle dominates the frame's red pixels (unlike an
            # electrical cabinet that has bright red alarm beacons outside the inner panel).
            total_red = int((masks['red'] > 0).sum())
            if total_red > 0 and (red_inside / float(total_red)) < 0.55:
                continue

            score = (
                0.55
                + 0.25 * min(1.0, white_ratio / 0.80)
                + 0.20 * min(1.0, red_inside / 150.0)
            )
            if score > best_score:
                best_score = score
                pad = int(radius * 0.30)
                best = Detection(
                    device_type='gauge',
                    confidence=min(0.98, round(score, 3)),
                    bbox=_clamp_bbox(
                        int(cx - radius - pad),
                        int(cy - radius - pad),
                        int(2 * (radius + pad)),
                        int(2 * (radius + pad)),
                        img_w,
                        img_h,
                    ),
                    evidence=(
                        f'white_dial_r={radius:.1f}, white_ratio={white_ratio:.2f}, '
                        f'red_needle_px={red_inside}'
                    ),
                    aux={'dial_center': (cx, cy), 'dial_radius': radius, 'red_px': red_inside},
                )
        return best

    def _detect_cabinet(
        self,
        masks: dict,
        img_w: int,
        img_h: int,
        has_valve: bool,
        has_gauge: bool,
    ) -> Optional[Detection]:
        # Electrical cabinet is identified by glowing green or red status indicator/beacon clusters
        # when not already explained by a pressure gauge dial or valve handwheel.
        if has_valve or has_gauge:
            return None

        ind_mask = cv2.bitwise_or(masks['green'], masks['red'])
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        merged = cv2.morphologyEx(ind_mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(merged, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        valid_boxes = []
        total_green = 0
        total_red = 0
        for cnt in contours:
            x, y, bw, bh = cv2.boundingRect(cnt)
            g_px = int((masks['green'][y:y + bh, x:x + bw] > 0).sum())
            r_px = int((masks['red'][y:y + bh, x:x + bw] > 0).sum())
            if g_px + r_px < self.cfg.cabinet_indicator_min_pixels:
                continue
            if bw > img_w * 0.35 or bh > img_h * 0.35:
                continue
            valid_boxes.append((x, y, bw, bh, g_px, r_px))
            total_green += g_px
            total_red += r_px

        if not valid_boxes:
            return None

        # Cluster indicators around the strongest indicator
        valid_boxes.sort(key=lambda b: b[4] + b[5], reverse=True)
        anchor = valid_boxes[0]
        ax, ay = anchor[0] + anchor[2] * 0.5, anchor[1] + anchor[3] * 0.5
        cluster = [
            b for b in valid_boxes
            if math.hypot((b[0] + b[2] * 0.5) - ax, (b[1] + b[3] * 0.5) - ay) <= img_w * 0.32
        ]
        xs = [b[0] for b in cluster] + [b[0] + b[2] for b in cluster]
        ys = [b[1] for b in cluster] + [b[1] + b[3] for b in cluster]
        cx0, cy0, cx1, cy1 = min(xs), min(ys), max(xs), max(ys)
        cw, ch = max(40, cx1 - cx0), max(40, cy1 - cy0)
        span = max(cw, ch, 80)

        # Expand downward/sideways around indicator cluster to cover cabinet front enclosure
        cab_x = int((cx0 + cx1) * 0.5 - span * 1.4)
        cab_y = int(cy0 - span * 0.7)
        cab_w = int(span * 2.8)
        cab_h = int(span * 4.2)
        bbox = _clamp_bbox(cab_x, cab_y, cab_w, cab_h, img_w, img_h)

        c_green = sum(b[4] for b in cluster)
        c_red = sum(b[5] for b in cluster)
        signal_px = max(c_green, c_red)
        score = 0.62 + 0.32 * min(1.0, signal_px / 400.0)
        return Detection(
            device_type='cabinet',
            confidence=min(0.97, round(score, 3)),
            bbox=bbox,
            evidence=f'cabinet_indicators green_px={c_green}, red_px={c_red}, clusters={len(cluster)}',
            aux={
                'indicator_bbox': (cx0, cy0, cw, ch),
                'green_px': c_green,
                'red_px': c_red,
            },
        )
