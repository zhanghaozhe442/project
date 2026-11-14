#!/usr/bin/env bash
set -e
preview_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
for preview_env_dir in "$preview_script_dir" "$preview_script_dir/.." "$preview_script_dir/../.." "$preview_script_dir/../../.."; do
    if [ -f "$preview_env_dir/agv_env.sh" ]; then
        source "$preview_env_dir/agv_env.sh"
        break
    fi
done
if [ -f "$preview_script_dir/web_preview.py" ]; then
    export PYTHONPATH="$preview_script_dir/..${PYTHONPATH:+:$PYTHONPATH}"
fi
exec "${AGV_PYTHON_EXECUTABLE:-python3}" -m agv_vision.web_preview "$@"
