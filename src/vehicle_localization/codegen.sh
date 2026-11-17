#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$0")"

OUTPUT_DIR="generated"
uv run --locked python -m codegen --output-dir "$OUTPUT_DIR"
