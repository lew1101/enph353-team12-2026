import argparse
import os
from pathlib import Path

import casadi as ca

from .measurements import barometer_model, lidar_model, optical_flow_model
from .measurements.lidar import height_initialization_model
from .model import error_state_model, injection_model, nominal_model

DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parent.parent / "generated"

CODEGEN_OPTIONS = {
    "include_math": False,  # include <tgmath.h> instead
    "with_header": True,
    "with_export": False,
    "casadi_real": "float",
    "casadi_int": "int",
}


def generate(output_dir: Path) -> None:
    output_dir = output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    eskf_cg = ca.CodeGenerator("eskf_codegen.c", CODEGEN_OPTIONS)
    eskf_cg.add_include("tgmath.h")
    eskf_cg.add(nominal_model())
    eskf_cg.add(error_state_model())
    eskf_cg.add(injection_model())
    eskf_cg.generate(str(output_dir) + os.sep)

    measurements_cg = ca.CodeGenerator("measurements_codegen.c", CODEGEN_OPTIONS)
    measurements_cg.add_include("tgmath.h")
    measurements_cg.add(lidar_model())
    measurements_cg.add(height_initialization_model())
    measurements_cg.add(optical_flow_model())
    measurements_cg.add(barometer_model())
    measurements_cg.generate(str(output_dir) + os.sep)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
    )
    args = parser.parse_args()

    generate(args.output_dir)


if __name__ == "__main__":
    main()
