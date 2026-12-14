#!/usr/bin/env bash
# Configure and build into ./build, then run the selftest.
# Anchored to this file, not to the current directory.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

cmake -S "$ROOT" -B "$ROOT/build"
cmake --build "$ROOT/build" -j"$(nproc)"
echo
"$ROOT/build/mannequin_selftest"
