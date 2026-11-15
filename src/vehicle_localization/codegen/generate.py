#!/usr/bin/env python3

import argparse
import os
from pathlib import Path
from shutil import move

import casadi as ca

from .measurements import lidar_model, optical_flow_model
from .model import error_state_model, nominal_model

DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parent.parent / "generated"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
    )
    args = parser.parse_args()

    output_dir: Path = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    src_dir = output_dir / "src"
    include_dir = output_dir / "include"

    src_dir.mkdir(parents=True, exist_ok=True)
    include_dir.mkdir(parents=True, exist_ok=True)

    models = [
        nominal_model(),
        error_state_model(),
        lidar_model(),
        optical_flow_model(),
    ]

    for model in models:
        name = model.name()

        generator = ca.CodeGenerator(f"{name}.c", {"with_header": True})
        generator.add(model)
        generator.generate(str(src_dir) + os.sep)

        move(
            str(src_dir / f"{name}.h"),
            str(include_dir / f"{name}.h"),
        )


if __name__ == "__main__":
    main()
