import argparse
import os
from pathlib import Path

import casadi as ca

from .measurements import lidar_model, optical_flow_model
from .model import error_state_model, injection_model, nominal_model

DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parent.parent / "generated"

CODEGEN_OPTIONS = {
    "with_header": True,
    "casadi_real": "float",
    "casadi_int": "int",
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
    )
    args = parser.parse_args()

    output_dir: Path = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    # ESKF propagation
    eskf = ca.CodeGenerator(
        "eskf_codegen.c",
        CODEGEN_OPTIONS,
    )

    eskf.add(nominal_model())
    eskf.add(error_state_model())
    eskf.add(injection_model())
    eskf.generate(str(output_dir) + os.sep)

    # Sensor measurement models
    measurements = ca.CodeGenerator(
        "measurements_codegen.c",
        CODEGEN_OPTIONS,
    )

    measurements.add(lidar_model())
    measurements.add(optical_flow_model())
    measurements.generate(str(output_dir) + os.sep)


if __name__ == "__main__":
    main()
