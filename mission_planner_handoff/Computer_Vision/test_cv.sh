#!/usr/bin/env bash
set -e
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export PYTHONDONTWRITEBYTECODE=1
exec "${CV_PYTHON:-python3}" "$here/image_inference.py" "$here/examples/positive.png" "$here/examples/negative.png" --expect-count 1 --expect-count 0 "$@"
