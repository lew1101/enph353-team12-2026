from functools import cache
from pathlib import Path

import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont
from torchvision.io import decode_jpeg, encode_jpeg
from torchvision.transforms import InterpolationMode, v2
from torchvision.transforms.v2 import functional as F


def generate_clueboards(texts: np.ndarray):
    with Image.open(Path(__file__).with_name("clue_banner.png")) as banner:
        blank_board = banner.convert("RGB")

    font = ImageFont.truetype("/usr/share/fonts/truetype/ubuntu/UbuntuMono-R.ttf", 90)
    font_color = (0, 0, 255)

    images = np.empty((len(texts), blank_board.height, blank_board.width, 3), dtype=np.uint8)
    for i, (desc_text, clue_text) in enumerate(texts):
        board = blank_board.copy()
        draw = ImageDraw.Draw(board)
        draw.text((250, 30), desc_text, fill=font_color, font=font)
        draw.text((30, 250), clue_text, fill=font_color, font=font)
        images[i] = np.asarray(board)[..., ::-1]

    return images


# Front camera: 1080 px wide, 60° horizontal FOV, Gaussian noise sigma 0.007.
# Gazebo's textured banner is 0.15 m wide and 0.10 m high.
FOCAL_LENGTH_PX = 1080 / (2 * np.tan(np.deg2rad(60) / 2))
CAMERA_NOISE_STD = 0.007
RECTIFICATION_PADDING = 32


class RandomUnevenLighting(v2.Transform):
    def make_params(self, flat_inputs):
        angle, gradient, center_x, center_y, radius, hotspot = torch.rand(6).tolist()

        return {
            "angle": angle * 2 * np.pi,
            "gradient": 0.15 + 0.25 * gradient,
            "center_x": 2 * center_x - 1,
            "center_y": 2 * center_y - 1,
            "radius": 0.35 + 0.45 * radius,
            "hotspot": 0.8 * (hotspot - 0.5),
        }

    def transform(self, image, params):
        height, width = image.shape[-2:]
        x = torch.linspace(-1, 1, width, device=image.device, dtype=image.dtype)[None, :]
        y = torch.linspace(-1, 1, height, device=image.device, dtype=image.dtype)[:, None]

        direction = (x * np.cos(params["angle"]) + y * np.sin(params["angle"])) / np.sqrt(2)
        radius_sq = (x - params["center_x"]).square() + (y - params["center_y"]).square()
        local_light = torch.exp(-radius_sq / (2 * params["radius"] ** 2))
        gain = 1 + params["gradient"] * direction + params["hotspot"] * local_light

        return (image * gain).clamp(0, 1)


def apply_motion_blur(image: torch.Tensor, angle: float, length: int) -> torch.Tensor:
    kernel = torch.zeros((1, length, length), dtype=image.dtype)
    kernel[0, length // 2] = 1
    kernel = F.rotate(kernel, angle, interpolation=InterpolationMode.BILINEAR)
    weights = (kernel / kernel.sum()).unsqueeze(0).expand(image.shape[0], -1, -1, -1)
    padded = F.pad(image, length // 2, padding_mode="edge")
    return torch.nn.functional.conv2d(padded.unsqueeze(0), weights, groups=image.shape[0])[0]


class SimulatedCameraCapture(v2.Transform):
    def make_params(self, flat_inputs):
        distance, angle, blur, blur_angle = torch.rand(4).tolist()
        distance_m = 0.55 + 0.85 * distance
        yaw_cosine = np.cos(np.deg2rad(45 * angle))
        capture_width = round(FOCAL_LENGTH_PX * 0.15 * yaw_cosine / distance_m)
        capture_height = round(FOCAL_LENGTH_PX * 0.10 / distance_m)

        return {
            "size": [capture_height, capture_width],
            "blur": blur,
            "blur_angle": 180 * blur_angle,
        }

    def transform(self, image, params):
        image = F.resize(image, params["size"], antialias=True)
        blur = params["blur"]
        if blur < 0.25:
            image = apply_motion_blur(image, params["blur_angle"], 3 if blur < 0.20 else 5)
        noise = torch.randn(image.shape, dtype=image.dtype, device=image.device) * CAMERA_NOISE_STD
        return (image + noise).clamp(0, 1)


class RandomRectificationJitter(v2.Transform):
    def make_params(self, flat_inputs):
        scale_x, scale_y, shift_x, shift_y = torch.rand(4).tolist()
        return {
            # Leave room for the last glyph on full-length clues.
            "scale_x": 0.94 + 0.08 * scale_x,
            "scale_y": 0.95 + 0.10 * scale_y,
            "shift_x": 0.025 * (shift_x - 0.5),
            "shift_y": 0.05 * (shift_y - 0.5),
        }

    def transform(self, image, params):
        height, width = image.shape[-2:]
        output_height = height - 2 * RECTIFICATION_PADDING
        output_width = width - 2 * RECTIFICATION_PADDING
        scaled_height = round(height * params["scale_y"])
        scaled_width = round(width * params["scale_x"])
        scaled = F.resize(image, [scaled_height, scaled_width], antialias=True)
        top = (scaled_height - output_height) // 2 - round(output_height * params["shift_y"])
        left = (scaled_width - output_width) // 2 - round(output_width * params["shift_x"])
        return F.crop(scaled, top, left, output_height, output_width)


@cache
def build_clueboard_augment(height: int, width: int) -> v2.Compose:
    projective_jitter = v2.Compose(
        [
            v2.RandomApply(
                [
                    v2.RandomRotation(degrees=3.5, interpolation=InterpolationMode.BILINEAR),
                ],
                p=0.7,
            ),
            v2.RandomPerspective(
                distortion_scale=0.035,
                p=0.75,
                interpolation=InterpolationMode.BILINEAR,
            ),
            v2.CenterCrop((height, width)),
        ]
    )
    return v2.Compose(
        [
            v2.ToImage(),
            # The track generator writes JPEG board textures before Gazebo renders them.
            v2.Lambda(lambda image: decode_jpeg(encode_jpeg(image, quality=95))),
            v2.ToDtype(torch.float32, scale=True),
            SimulatedCameraCapture(),
            v2.Resize((height, width), antialias=True),
            v2.ColorJitter(brightness=(0.35, 1.45), contrast=0.15, saturation=0.10),
            v2.RandomApply([RandomUnevenLighting()], p=0.75),
            v2.Pad(RECTIFICATION_PADDING, padding_mode="edge"),
            v2.RandomChoice([projective_jitter, RandomRectificationJitter()]),
            v2.ToDtype(torch.uint8, scale=True),
        ]
    )


def augment_clueboard(board: np.ndarray, rng: torch.Generator) -> np.ndarray:
    """Augment one BGR board using the supplied CPU generator."""
    pipeline = build_clueboard_augment(*board.shape[:2])

    with torch.random.fork_rng(devices=[]):
        torch.random.set_rng_state(rng.get_state())
        image = pipeline(board[..., ::-1].copy())
        rng.set_state(torch.random.get_rng_state())

    return image.flip(0).permute(1, 2, 0).contiguous().numpy()


def generate_augmented_clueboards(texts: np.ndarray, rng: torch.Generator) -> np.ndarray:
    # The rectifier's output size comes from this same banner template.
    boards = generate_clueboards(texts)

    for i, board in enumerate(boards):
        boards[i] = augment_clueboard(board, rng)

    return boards
