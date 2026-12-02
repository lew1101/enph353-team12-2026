import argparse
from pathlib import Path

import cv2
import numpy as np

from .crest_detection import CrestDetector, red_crest_mask

BORDER_SEARCH_PX = 48
BORDER_SAMPLE_COUNT = 32
MIN_BORDER_GRADIENT = 2.25
BORDER_INLIER_TOLERANCE_PX = 6.0
MIN_BORDER_SUPPORT = 0.70
MAX_BORDER_SLOPE = 0.25

MAX_CREST_ALIGNMENT_ERROR_PX = 18.0
MIN_IMAGE_EDGE_PX = 36.0
IMAGE_MARGIN_PX = 3

BLUE_BORDER_HSV_MIN = (95, 65, 32)
BLUE_BORDER_HSV_MAX = (135, 255, 255)
MIN_BANNER_FRAME_AREA_RATIO = 0.35
MAX_BANNER_FRAME_AREA_RATIO = 0.85
BANNER_POLYGON_TOLERANCE = 0.015

BANNER_CREST_REGION_FRACTION = 0.4
MIN_BANNER_NEUTRAL_FRACTION = 0.65
MIN_BANNER_RED_FRACTION = 0.005
BANNER_NEUTRAL_SATURATION_MAX = 65
BANNER_NEUTRAL_VALUE_MIN = 32

IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png"}


def fit_border(gradient, expected_px):
    height, width = gradient.shape
    sample_positions = np.linspace(
        BORDER_SEARCH_PX + (width - 2 * BORDER_SEARCH_PX) * 0.14,
        width - BORDER_SEARCH_PX - (width - 2 * BORDER_SEARCH_PX) * 0.14,
        BORDER_SAMPLE_COUNT,
    ).astype(int)

    first = max(0, expected_px - BORDER_SEARCH_PX + IMAGE_MARGIN_PX)
    last = min(height, expected_px + BORDER_SEARCH_PX - IMAGE_MARGIN_PX + 1)
    start_x, end_x = sample_positions[[0, -1]]
    search = gradient[first:last, start_x : end_x + 1]
    edge_mask = (search >= MIN_BORDER_GRADIENT).astype(np.uint8)
    span = end_x - start_x

    lines = cv2.HoughLinesP(
        edge_mask,
        rho=1,
        theta=np.pi / 180,
        threshold=BORDER_SAMPLE_COUNT,
        minLineLength=int(span * 0.55),
        maxLineGap=int(span * 0.10),
    )
    if lines is None:
        return None

    borders = []
    offsets = np.arange(-int(BORDER_INLIER_TOLERANCE_PX), int(BORDER_INLIER_TOLERANCE_PX) + 1)

    for x0, y0, x1, y1 in lines.reshape(-1, 4):
        if x0 == x1 or abs(y1 - y0) > MAX_BORDER_SLOPE * abs(x1 - x0):
            continue

        slope = (y1 - y0) / (x1 - x0)
        predicted = first + y0 + slope * (sample_positions - start_x - x0)
        search_rows = np.rint(predicted).astype(int) + offsets[:, None]
        search_rows = np.clip(search_rows, first, last - 1)

        columns = gradient[search_rows, sample_positions]
        strongest = columns.argmax(axis=0)
        peaks = columns[strongest, np.arange(BORDER_SAMPLE_COUNT)]
        reliable = peaks >= MIN_BORDER_GRADIENT
        if reliable.mean() < MIN_BORDER_SUPPORT:
            continue

        inlier_positions = sample_positions[reliable]
        if np.ptp(inlier_positions) < 0.75 * span:
            continue

        edge_rows = search_rows[strongest, np.arange(BORDER_SAMPLE_COUNT)]
        points = np.column_stack((inlier_positions, edge_rows[reliable])).astype(np.float32)
        dx, dy, x, y = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        if abs(dx) < 1e-6 or abs(dy) > MAX_BORDER_SLOPE * abs(dx):
            continue

        slope = dy / dx
        intercept = y - slope * x
        distance = abs(slope * (start_x + end_x) / 2 + intercept - expected_px)
        borders.append((distance, slope, intercept))

    if not borders:
        return None

    _, slope, intercept = min(borders)
    return slope, intercept


class BoardRectifier:
    def __init__(self, template_path):
        self.detector = CrestDetector(template_path)
        self.width, self.height = self.detector.template_size

        self.output_corners = np.array(
            [
                [0.0, 0.0],
                [float(self.width - 1), 0.0],
                [float(self.width - 1), float(self.height - 1)],
                [0.0, float(self.height - 1)],
            ],
            dtype=np.float32,
        )
        self.padding_transform = np.array(
            [[1, 0, BORDER_SEARCH_PX], [0, 1, BORDER_SEARCH_PX], [0, 0, 1]], dtype=float
        )

    def rectify(self, image):
        for _, transform in self.find_board_warps(image):
            yield cv2.warpPerspective(image, transform, (self.width, self.height))

    def rectify_largest(self, image):
        best = max(self.find_board_warps(image), key=lambda candidate: candidate[0], default=None)
        if best is None:
            return None

        _, transform = best
        return cv2.warpPerspective(image, transform, (self.width, self.height))

    def find_board_warps(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        blue = cv2.inRange(hsv, BLUE_BORDER_HSV_MIN, BLUE_BORDER_HSV_MAX)

        accepted_corners = []
        for crest in self.detector.match_crests(image):
            invertible, image_to_template = cv2.invert(crest.template_to_image)
            if not invertible:
                continue

            image_to_padded = self.padding_transform @ image_to_template
            _, padded_to_image = cv2.invert(image_to_padded)

            for border_channel in (blue, gray):
                provisional = cv2.warpPerspective(
                    border_channel,
                    image_to_padded,
                    (self.width + 2 * BORDER_SEARCH_PX, self.height + 2 * BORDER_SEARCH_PX),
                    borderMode=cv2.BORDER_REPLICATE,
                )
                corners_padded = self.fit_corners(provisional)
                if corners_padded is None:
                    continue

                corners = cv2.perspectiveTransform(corners_padded[None], padded_to_image)[0]
                corners = corners.astype(np.float32)
                if not self.valid_corners(corners, image.shape):
                    continue

                if any(
                    np.max(np.linalg.norm(corners - previous, axis=1)) < IMAGE_MARGIN_PX
                    for previous in accepted_corners
                ):
                    break

                image_to_output = cv2.getPerspectiveTransform(corners, self.output_corners)
                crest_output = cv2.perspectiveTransform(
                    crest.image_points_px[None], image_to_output
                )[0]
                crest_error = np.linalg.norm(crest_output - crest.template_points_px, axis=1)
                if not np.isfinite(crest_error).all() or (
                    np.median(crest_error) > MAX_CREST_ALIGNMENT_ERROR_PX
                ):
                    continue

                accepted_corners.append(corners)
                yield cv2.contourArea(corners), image_to_output
                break

        if not accepted_corners:
            yield from self.find_blue_frame_warps(hsv, blue)

    def find_blue_frame_warps(self, hsv, blue):
        contours, hierarchy = cv2.findContours(blue, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
        if hierarchy is None:
            return

        crest_height = int(self.height * BANNER_CREST_REGION_FRACTION)
        crest_width = int(self.width * BANNER_CREST_REGION_FRACTION)

        for contour, (_, _, _, parent) in zip(contours, hierarchy[0], strict=True):
            if parent < 0:
                continue

            area = cv2.contourArea(contour)
            frame_area = cv2.contourArea(contours[parent])
            if frame_area <= 0 or not (
                MIN_BANNER_FRAME_AREA_RATIO <= area / frame_area <= MAX_BANNER_FRAME_AREA_RATIO
            ):
                continue

            tolerance = BANNER_POLYGON_TOLERANCE * cv2.arcLength(contour, True)
            quad = cv2.approxPolyDP(contour, tolerance, True)
            if len(quad) != 4:
                continue

            corners = quad.reshape(4, 2).astype(np.float32)
            corners = np.roll(corners, -int(np.argmin(corners.sum(axis=1))), axis=0)
            if cv2.contourArea(corners, oriented=True) < 0:
                corners = corners[[0, 3, 2, 1]]
            if not self.valid_corners(corners, hsv.shape):
                continue

            transform = cv2.getPerspectiveTransform(corners, self.output_corners)
            banner = cv2.warpPerspective(hsv, transform, (self.width, self.height))
            neutral = (banner[:, :, 1] < BANNER_NEUTRAL_SATURATION_MAX) & (
                banner[:, :, 2] > BANNER_NEUTRAL_VALUE_MIN
            )
            if neutral.mean() < MIN_BANNER_NEUTRAL_FRACTION:
                continue

            crest = red_crest_mask(banner[:crest_height, :crest_width])
            if crest.mean() >= MIN_BANNER_RED_FRACTION:
                yield area, transform

    def fit_corners(self, image):
        gradient_x = cv2.Sobel(image, cv2.CV_32F, 1, 0, scale=0.125)
        gradient_y = cv2.Sobel(image, cv2.CV_32F, 0, 1, scale=0.125)

        top = fit_border(-gradient_y, BORDER_SEARCH_PX)
        bottom = fit_border(gradient_y, BORDER_SEARCH_PX + self.height - 1)
        left = fit_border(-gradient_x.T, BORDER_SEARCH_PX)
        right = fit_border(gradient_x.T, BORDER_SEARCH_PX + self.width - 1)
        if top is None or bottom is None or left is None or right is None:
            return None

        return np.array(
            [
                intersect_edges(top, left),
                intersect_edges(top, right),
                intersect_edges(bottom, right),
                intersect_edges(bottom, left),
            ]
        )

    @staticmethod
    def valid_corners(corners, image_shape):
        height, width = image_shape[:2]
        return (
            np.isfinite(corners).all()
            and (corners >= IMAGE_MARGIN_PX).all()
            and (corners <= (width - 1 - IMAGE_MARGIN_PX, height - 1 - IMAGE_MARGIN_PX)).all()
            and cv2.isContourConvex(corners)
            and cv2.contourArea(corners, oriented=True) > 0
            and (
                np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1) >= MIN_IMAGE_EDGE_PX
            ).all()
        )


def intersect_edges(row, column):
    row_slope, row_offset = row
    column_slope, column_offset = column

    x = (column_slope * row_offset + column_offset) / (1 - column_slope * row_slope)
    return x, row_slope * x + row_offset


def export_main():
    parser = argparse.ArgumentParser(description="Export rectified board images from photos.")
    parser.add_argument("--template", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("inputs", type=Path, nargs="+", help="Image files or image directories")
    args = parser.parse_args()

    cv2.setNumThreads(1)
    rectifier = BoardRectifier(str(args.template))

    inputs = []
    for path in args.inputs:
        if path.is_dir():
            inputs.extend(
                p
                for p in sorted(path.iterdir())
                if p.is_file() and p.suffix.lower() in IMAGE_EXTENSIONS
            )
        elif path.is_file():
            inputs.append(path)
        else:
            parser.error(f"Input does not exist: {path}")

    if not inputs:
        parser.error("No input images found.")

    try:
        args.output.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error(f"Output directory already exists: {args.output}")

    saved = 0
    for image_index, path in enumerate(inputs, start=1):
        image = cv2.imread(str(path))
        if image is None:
            print(f"Could not read {path}")
            continue

        for board_index, board in enumerate(rectifier.rectify(image), start=1):
            target = args.output / f"{image_index:06d}_{path.stem}_{board_index:02d}.png"
            if not cv2.imwrite(str(target), board):
                raise OSError(f"Could not write {target}")
            saved += 1

    print(f"Saved {saved} boards from {len(inputs)} images to {args.output}")
    return 0 if saved else 1
