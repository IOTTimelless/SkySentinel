"""Image quality assessment before equipment detection."""
import cv2
import numpy as np

from sky_sentinel_perception.core.models import PerceptionConfig, QualityReport


class ImageQualityAssessor:
    """Evaluates sharpness, brightness, exposure, occlusion, and image validity."""

    def __init__(self, config: PerceptionConfig) -> None:
        self.cfg = config

    def assess(self, bgr: np.ndarray) -> QualityReport:
        if bgr is None or not isinstance(bgr, np.ndarray) or bgr.ndim != 3 or bgr.shape[2] != 3:
            return QualityReport(
                status='IMAGE_QUALITY_LOW',
                acceptable=False,
                sharpness=0.0,
                mean_brightness=0.0,
                underexposed_ratio=1.0,
                overexposed_ratio=0.0,
                occlusion_ratio=1.0,
                width=0,
                height=0,
                reason='invalid_image_buffer',
            )

        h, w = bgr.shape[:2]
        if w < self.cfg.min_image_width or h < self.cfg.min_image_height:
            return QualityReport(
                status='IMAGE_QUALITY_LOW',
                acceptable=False,
                sharpness=0.0,
                mean_brightness=0.0,
                underexposed_ratio=0.0,
                overexposed_ratio=0.0,
                occlusion_ratio=0.0,
                width=w,
                height=h,
                reason=f'resolution_too_low({w}x{h})',
            )

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        mean_brightness = float(gray.mean())
        underexposed_ratio = float((gray < 15).mean())
        overexposed_ratio = float((gray > 240).mean())

        # Estimate occlusion via low-gradient / uniform dark blocks in the central inspection region.
        cy0, cy1 = int(h * 0.15), int(h * 0.85)
        cx0, cx1 = int(w * 0.15), int(w * 0.85)
        center = gray[cy0:cy1, cx0:cx1]
        gx = cv2.Sobel(center, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(center, cv2.CV_32F, 0, 1, ksize=3)
        grad_mag = cv2.magnitude(gx, gy)
        flat_dark = (grad_mag < 3.0) & ((center < 18) | (center > 245))
        occlusion_ratio = float(flat_dark.mean())

        reasons = []
        if sharpness < self.cfg.min_sharpness_laplacian:
            reasons.append(f'blurry(lap={sharpness:.1f}<{self.cfg.min_sharpness_laplacian:.1f})')
        if mean_brightness < self.cfg.min_mean_brightness:
            reasons.append(f'too_dark(mean={mean_brightness:.1f}<{self.cfg.min_mean_brightness:.1f})')
        if mean_brightness > self.cfg.max_mean_brightness:
            reasons.append(f'too_bright(mean={mean_brightness:.1f}>{self.cfg.max_mean_brightness:.1f})')
        if underexposed_ratio > self.cfg.max_underexposed_ratio:
            reasons.append(f'underexposed(ratio={underexposed_ratio:.2f})')
        if overexposed_ratio > self.cfg.max_overexposed_ratio:
            reasons.append(f'overexposed(ratio={overexposed_ratio:.2f})')
        if occlusion_ratio > self.cfg.max_occlusion_ratio:
            reasons.append(f'occluded(ratio={occlusion_ratio:.2f})')

        acceptable = len(reasons) == 0
        return QualityReport(
            status='OK' if acceptable else 'IMAGE_QUALITY_LOW',
            acceptable=acceptable,
            sharpness=sharpness,
            mean_brightness=mean_brightness,
            underexposed_ratio=underexposed_ratio,
            overexposed_ratio=overexposed_ratio,
            occlusion_ratio=occlusion_ratio,
            width=w,
            height=h,
            reason='ok' if acceptable else '; '.join(reasons),
        )
