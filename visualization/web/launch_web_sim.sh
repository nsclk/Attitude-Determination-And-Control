#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${PORT:-8765}"
URL="http://localhost:${PORT}/web/index.html"

if [ ! -d "${SCRIPT_DIR}/node_modules/three" ]; then
  echo "[launch_web_sim] Installing local Three.js package..."
  (cd "${SCRIPT_DIR}" && npm install --no-audit --no-fund)
fi

echo "[launch_web_sim] Starting CubeSat ADCS 3D Mission Control at ${URL}"
if command -v open >/dev/null 2>&1; then
  (sleep 0.9 && open "${URL}") &
fi

exec node "${SCRIPT_DIR}/server.mjs"
