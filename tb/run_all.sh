#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PY="${PYTHON:-$ROOT/.venv/bin/python}"
if [ ! -x "$PY" ]; then
    PY="$(command -v python3)"
fi

echo "=== 1. LOOM v2 Python Reference Model Test Suite ==="
"$PY" "$ROOT/sim/test_v2.py"

echo ""
echo "=== 2. LOOM v2 RTL Lint, Latch Check & CXXRTL Full-Chip Verification ==="
"$PY" "$ROOT/tb/verify_rtl.py"
