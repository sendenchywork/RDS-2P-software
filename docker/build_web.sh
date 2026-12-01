#!/usr/bin/env bash
# Compatibility entry point. PowerShell uses node docker/web.mjs directly.
# ROS_MANIFEST is required unless docker/web.mjs setup generated one.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE=build
case "${1:-}" in
  --prepare-only) MODE=prepare; shift ;;
  --docker) shift ;;
esac
[ "${PREPARE_ONLY:-0}" = "1" ] && MODE=prepare
exec node "$SCRIPT_DIR/web.mjs" "$MODE" "$@"
