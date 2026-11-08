#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

echo "Consolidating compile commands..."

if ! command -v jq >/dev/null 2>&1; then
    echo "Error: Missing dependency: jq"
    echo "Install with: sudo apt install jq"
    exit 1
fi

mapfile -d '' -t files < <(find build -name compile_commands.json -print0)

if ((${#files[@]} == 0)); then
    echo "Error: No compilation databases found in build/"
    exit 1
fi

tmp_file=$(mktemp)
trap 'rm -f "$tmp_file"' EXIT

jq -s 'add' "${files[@]}" > "$tmp_file"
mv "$tmp_file" compile_commands.json

echo "Generated compile_commands.json"
