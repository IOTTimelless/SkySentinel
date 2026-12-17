"""Per-equipment specialized state recognition (valve, gauge, cabinet)."""
import math

import cv2
import numpy as np

from sky_sentinel_perception.core.models import Detection, PerceptionConfig, StateAssessment


class EquipmentStateRecognizer:
    """Specialized visual state recognizer per industrial equipment type."""

    def __init__(self, config: PerceptionConfig) -> None:
        self.cfg = config

    def recognize(self, bgr: np.ndarray, detection: Detection) -> StateAssessment:
        if detection.device_type == 'valve':
            return self._recognize_valve(bgr, detection)
        if detection.device_type == 'gauge':
            return self._recognize_gauge(bgr, detection)
        if detection.device_type == 'cabinet':
            return self._recognize_cabinet(bgr, detection)
        return StateAssessment(
            device_state='UNKNOWN',
            anomaly_type='UNKNOWN',
            confidence=0.0,
            evidence=f'unsupported_device_type={detection.device_type}',
        )

    def _recognize_valve(self, bgr: np.ndarray, detection: Detection) -> StateAssessment:
        h, w = bgr.shape[:2]
        wx, wy, ww, wh = detection.aux.get('wheel_bbox', detection.bbox)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        # Leak markers appear beneath the handwheel (emissive blue-cyan droplets).
        rx0 = max(0, int(wx - 0.55 * ww))
        rx1 = min(w, int(wx + 1.55 * ww))
        ry0 = max(0, int(wy + 0.65 * wh))
        ry1 = min(h, int(wy + 2.35 * wh))
        if rx1 <= rx0 or ry1 <= ry0:
            return StateAssessment('UNKNOWN', 'UNKNOWN', 0.2, evidence='valve_leak_roi_out_of_frame')

        roi = hsv[ry0:ry1, rx0:rx1]
        leak_mask = cv2.inRange(roi, (86, 130, 120), (116, 255, 255))
        # Filter out long thin horizontal wall guide stripes (aspect > 4.5)
        contours, _ = cv2.findContours(leak_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        leak_px = 0
        blobs = 0
        for cnt in contours:
            bx, by, bw, bh = cv2.boundingRect(cnt)
            px = int((leak_mask[by:by + bh, bx:bx + bw] > 0).sum())
            if px < 6:
                continue
            aspect = max(bw, bh) / float(max(1, min(bw, bh)))
            if aspect > 4.5 and bw > bh:
                continue
            leak_px += px
            blobs += 1

        if leak_px >= self.cfg.valve_leak_min_pixels:
            conf = min(0.97, 0.72 + 0.25 * min(1.0, leak_px / 80.0))
            return StateAssessment(
                device_state='ABNORMAL',
                anomaly_type='VALVE_LEAK',
                confidence=round(conf, 3),
                evidence=f'leak_blue_px={leak_px}, blobs={blobs}',
            )
        return StateAssessment(
            device_state='NORMAL',
            anomaly_type='NONE',
            confidence=round(min(0.95, 0.75 + 0.20 * detection.confidence), 3),
            evidence=f'no_leak_below_wheel(leak_px={leak_px})',
        )

    def _recognize_gauge(self, bgr: np.ndarray, detection: Detection) -> StateAssessment:
        cx, cy = detection.aux.get('dial_center', (0.0, 0.0))
        radius = float(detection.aux.get('dial_radius', 0.0))
        if radius < 14.0:
            return StateAssessment('UNKNOWN', 'UNKNOWN', 0.2, evidence='dial_radius_too_small')

        h, w = bgr.shape[:2]
        x0 = max(0, int(cx - radius))
        y0 = max(0, int(cy - radius))
        x1 = min(w, int(cx + radius) + 1)
        y1 = min(h, int(cy + radius) + 1)
        roi = bgr[y0:y1, x0:x1]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        red = cv2.bitwise_or(
            cv2.inRange(hsv, (0, 125, 85), (9, 255, 255)),
            cv2.inRange(hsv, (168, 125, 85), (180, 255, 255)),
        )

        ys, xs = np.nonzero(red > 0)
        if len(xs) < 12:
            return StateAssessment('UNKNOWN', 'UNKNOWN', 0.25, evidence=f'insufficient_needle_px={len(xs)}')

        dx = (xs + x0) - cx
        dy = (ys + y0) - cy
        dist = np.hypot(dx, dy)
        # Keep pixels on the needle arm (away from center hub and outer bezel)
        ring = (dist >= radius * 0.14) & (dist <= radius * 0.88)
        if int(ring.sum()) < 8:
            return StateAssessment('UNKNOWN', 'UNKNOWN', 0.25, evidence='needle_pixels_not_in_arm_ring')

        mdx = float(dx[ring].mean())
        mdy = float(dy[ring].mean())
        # Dial 0 deg is straight up (0, -1), +deg is clockwise (+x)
        angle_deg = math.degrees(math.atan2(mdx, -mdy))
        if abs(angle_deg) > 148.0:
            return StateAssessment(
                device_state='UNKNOWN',
                anomaly_type='UNKNOWN',
                confidence=0.30,
                evidence=f'needle_in_dead_zone(angle={angle_deg:.1f}deg)',
            )

        clamped_deg = max(-135.0, min(135.0, angle_deg))
        pressure_mpa = (clamped_deg + 135.0) * 10.0 / 270.0
        if pressure_mpa >= self.cfg.gauge_overpressure_mpa:
            conf = min(0.97, 0.78 + 0.18 * min(1.0, (pressure_mpa - self.cfg.gauge_overpressure_mpa + 0.5) / 2.0))
            return StateAssessment(
                device_state='ABNORMAL',
                anomaly_type='GAUGE_OVERPRESSURE',
                confidence=round(conf, 3),
                estimated_reading=round(pressure_mpa, 2),
                evidence=f'needle_angle={angle_deg:.1f}deg, reading={pressure_mpa:.2f}MPa>=8.0MPa',
            )
        return StateAssessment(
            device_state='NORMAL',
            anomaly_type='NONE',
            confidence=round(min(0.96, 0.78 + 0.16 * detection.confidence), 3),
            estimated_reading=round(pressure_mpa, 2),
            evidence=f'needle_angle={angle_deg:.1f}deg, reading={pressure_mpa:.2f}MPa<8.0MPa',
        )

    def _recognize_cabinet(self, bgr: np.ndarray, detection: Detection) -> StateAssessment:
        bx, by, bw, bh = detection.bbox
        roi = bgr[by:by + bh, bx:bx + bw]
        if roi.size == 0:
            return StateAssessment('UNKNOWN', 'UNKNOWN', 0.2, evidence='empty_cabinet_roi')

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        red = cv2.bitwise_or(
            cv2.inRange(hsv, (0, 130, 90), (8, 255, 255)),
            cv2.inRange(hsv, (168, 130, 90), (180, 255, 255)),
        )
        green = cv2.inRange(hsv, (42, 110, 90), (88, 255, 255))
        orange = cv2.inRange(hsv, (6, 120, 100), (22, 255, 255))

        red_px = int((red > 0).sum())
        green_px = int((green > 0).sum())
        orange_px = int((orange > 0).sum())

        red_alarm = red_px >= self.cfg.cabinet_indicator_min_pixels and red_px > green_px * 1.8
        green_normal = green_px >= self.cfg.cabinet_indicator_min_pixels and green_px > red_px * 1.8
        door_open = orange_px >= self.cfg.cabinet_door_open_orange_min_pixels

        if red_alarm and door_open:
            return StateAssessment(
                device_state='ABNORMAL',
                anomaly_type='CABINET_DOOR_OPEN_AND_ALARM',
                confidence=0.95,
                evidence=f'red_px={red_px}, green_px={green_px}, inner_orange_btn_px={orange_px}',
            )
        if red_alarm:
            return StateAssessment(
                device_state='ABNORMAL',
                anomaly_type='CABINET_RED_ALARM',
                confidence=0.90,
                evidence=f'red_px={red_px}, green_px={green_px}',
            )
        if door_open:
            return StateAssessment(
                device_state='ABNORMAL',
                anomaly_type='CABINET_DOOR_OPEN',
                confidence=0.86,
                evidence=f'inner_orange_btn_px={orange_px}, green_px={green_px}',
            )
        if green_normal:
            return StateAssessment(
                device_state='NORMAL',
                anomaly_type='NONE',
                confidence=0.93,
                evidence=f'green_px={green_px}, red_px={red_px}, door_closed(orange_px={orange_px})',
            )
        return StateAssessment(
            device_state='UNKNOWN',
            anomaly_type='UNKNOWN',
            confidence=0.35,
            evidence=f'ambiguous_indicators(green={green_px}, red={red_px}, orange={orange_px})',
        )
