#!/usr/bin/env bash
# Thin wrapper forwarding to unified ./pi entry point
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$root_dir/pi" real "$@"
