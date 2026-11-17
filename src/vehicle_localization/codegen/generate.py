import argparse
import os
import subprocess
import tempfile
from pathlib import Path

from .generate_eskf import generate
from .generate_indices import generate_header

PACKAGE_DIR = Path(__file__).resolve().parent.parent
OUTPUTS = (
    Path("private/eskf_codegen.c"),
    Path("private/eskf_codegen.h"),
    Path("private/measurements_codegen.c"),
    Path("private/measurements_codegen.h"),
    Path("public/vehicle_localization/state_indices.h"),
)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=PACKAGE_DIR / "generated")
    parser.add_argument("--check", action="store_true", help="Compare with Git HEAD; write nothing")
    args = parser.parse_args()
    destination = args.output_dir.resolve()

    # Finish all symbolic generation before replacing any checked-in output.
    with tempfile.TemporaryDirectory(prefix="eskf-codegen-") as directory:
        temporary = Path(directory)

        generate(temporary / "private")
        indices = temporary / OUTPUTS[-1]
        indices.parent.mkdir(parents=True)
        indices.write_text(generate_header(), encoding="utf-8")

        for relative in OUTPUTS:
            path = temporary / relative
            # Stable UTF-8/LF output without incidental trailing whitespace.
            content = "\n".join(line.rstrip() for line in path.read_text().splitlines()) + "\n"
            path.write_bytes(content.encode("utf-8"))

        if args.check:
            root = Path(
                subprocess.check_output(
                    ["git", "rev-parse", "--show-toplevel"], cwd=PACKAGE_DIR, text=True
                ).strip()
            )

            failed = []
            for relative in OUTPUTS:
                output = destination / relative
                git_path = output.relative_to(root).as_posix()
                committed = subprocess.run(
                    ["git", "show", f"HEAD:{git_path}"], cwd=root, capture_output=True
                )
                expected = (temporary / relative).read_bytes()
                if (
                    committed.returncode
                    or committed.stdout != expected
                    or not output.is_file()
                    or output.read_bytes() != expected
                ):
                    failed.append(git_path)

            if failed:
                parser.exit(
                    1,
                    "Generated files differ from regeneration or Git HEAD:\n"
                    + "\n".join(failed)
                    + "\nRegenerate and commit these files.\n",
                )

            print("Generated files match regeneration and Git HEAD.")
            return

        for relative in OUTPUTS:
            output = destination / relative
            output.parent.mkdir(parents=True, exist_ok=True)
            # Stage beside the destination so replace is atomic across filesystems.
            with tempfile.NamedTemporaryFile(dir=output.parent, delete=False) as staged:
                staged.write((temporary / relative).read_bytes())
                staged_path = Path(staged.name)
            try:
                staged_path.chmod(0o644)
                os.replace(staged_path, output)
            finally:
                staged_path.unlink(missing_ok=True)

        print(f"Generated {len(OUTPUTS)} files in {destination}")


if __name__ == "__main__":
    main()
