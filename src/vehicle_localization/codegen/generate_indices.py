import argparse
import re
from pathlib import Path

from .state import IMU, ErrorState, ProcessNoise, State

CLASSES = (State, ErrorState, IMU, ProcessNoise)


def to_snake_case(name: str) -> str:
    return re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", name).upper()


def generate_header() -> str:
    lines = [
        "#pragma once",
        "",
        "// Auto-generated. Do not edit.",
        "",
        "enum {",
    ]

    for cls in CLASSES:
        prefix = to_snake_case(cls.__name__)

        for name, value in vars(cls).items():
            if name.startswith("_"):
                continue

            key = f"{prefix}_{name}"

            if isinstance(value, slice):
                if value.start is None or value.stop is None or value.step not in (None, 1):
                    raise ValueError(f"Invalid slice: {key}")

                lines.extend(
                    [
                        f"    {key}_OFFSET = {value.start},",
                        f"    {key}_SIZE = {value.stop - value.start},",
                    ]
                )
            elif isinstance(value, int):
                lines.append(f"    {key} = {value},")

        lines.append("")

    lines.append("};")
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate ESKF state indices")
    parser.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=Path("generated/state_indices_codegen.h"),
        help="Output header path",
    )
    args = parser.parse_args()

    args.output_dir.parent.mkdir(parents=True, exist_ok=True)

    output = args.output_dir / "state_indices.h"
    output.write_text(generate_header())


if __name__ == "__main__":
    main()
