#!/usr/bin/env bash
# Thin wrapper kept for old instructions; the Makefile is the single source of build flags.
# Needs an activated Emscripten SDK (source emsdk/emsdk_env.sh) and map_data.h.
set -euo pipefail
exec make wasm "$@"
