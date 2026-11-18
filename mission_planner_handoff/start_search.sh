#!/usr/bin/env bash
# Use the same environment, MA52 world and models as the manual operator entry.
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
exec bash ./run_ma52.sh --search
