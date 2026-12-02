from dataclasses import dataclass

import cv2
import numpy as np

MIN_CREST_AREA_PX2 = 65.0
MIN_CREST_SIDE_PX = 8
CREST_MATCH_HEIGHT_PX = 90

MIN_MATCH_COUNT = 9
MIN_INLIER_FRACTION = 0.65
MAX_REPROJECTION_ERROR_PX = 1.6


def red_crest_mask(hsv):
    hue, saturation, value = cv2.split(hsv)
    return ((hue < 12) | (hue > 168)) & (saturation > 100) & (value > 45)


@dataclass(frozen=True)
class CrestMatch:
    template_to_image: np.ndarray
    template_points_px: np.ndarray
    image_points_px: np.ndarray


class CrestDetector:
    def __init__(self, template_path):
        template = cv2.imread(template_path, cv2.IMREAD_GRAYSCALE)
        if template is None:
            raise ValueError(f"Cannot open crest template {template_path}")

        height, width = template.shape
        self.template_size = (width, height)

        self.sift = cv2.SIFT_create(contrastThreshold=0.015)
        mask = np.zeros_like(template)
        mask[15:198, 12:242] = 255
        self.keypoints, self.descriptors = self.sift.detectAndCompute(template, mask)
        if self.descriptors is None:
            raise ValueError("Crest template has no usable features")

        self.matcher = cv2.BFMatcher()

    def match_crests(self, image):
        red = red_crest_mask(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
        contours, _ = cv2.findContours(
            red.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        for contour in contours:
            if cv2.contourArea(contour) < MIN_CREST_AREA_PX2:
                continue
            x, y, width, height = cv2.boundingRect(contour)
            if min(width, height) < MIN_CREST_SIDE_PX:
                continue

            crop_x = max(0, x - width // 3)
            crop_y = max(0, y - height // 4)
            zoom = float(np.clip(CREST_MATCH_HEIGHT_PX / height, 1, 5))
            crop = gray[crop_y : y + 8 * height // 5, crop_x : x + 11 * width // 4]
            crop = cv2.resize(crop, None, fx=zoom, fy=zoom, interpolation=cv2.INTER_CUBIC)

            keypoints, descriptors = self.sift.detectAndCompute(crop, None)
            if descriptors is None or len(descriptors) < 2:
                continue

            matches_by_target = {}
            for best, second in self.matcher.knnMatch(self.descriptors, descriptors, k=2):
                if best.distance < 0.76 * second.distance:
                    previous = matches_by_target.get(best.trainIdx)
                    if previous is None or best.distance < previous.distance:
                        matches_by_target[best.trainIdx] = best

            matches = list(matches_by_target.values())
            if len(matches) < MIN_MATCH_COUNT:
                continue

            source = np.array([self.keypoints[match.queryIdx].pt for match in matches])
            target = np.array([keypoints[match.trainIdx].pt for match in matches]) / zoom
            target += (crop_x, crop_y)

            transform, inliers = cv2.findHomography(
                source, target, cv2.RANSAC, MAX_REPROJECTION_ERROR_PX
            )
            if transform is None or inliers is None or not np.isfinite(transform).all():
                continue

            selected = inliers.ravel().astype(bool)
            if int(selected.sum()) < MIN_MATCH_COUNT or selected.mean() < MIN_INLIER_FRACTION:
                continue

            yield CrestMatch(transform, source[selected], target[selected])
