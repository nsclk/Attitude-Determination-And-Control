#!/usr/bin/env bash
# CI Gate 1: ANSI C99 Flight Software Compilation, Zero-Malloc Audit & SIL Daemon Smoke Test
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

echo "==> [1/3] Static zero-malloc audit on embedded/codegen & embedded/fsw_sil_daemon.c"
if grep -rnE '\b(malloc|calloc|realloc|free)\s*\(' embedded/codegen/*.c embedded/fsw_sil_daemon.c; then
  echo "[FAIL] Dynamic heap allocation detected in flight software!"
  exit 1
fi
echo "  [PASS] 0 dynamic heap allocations (malloc/calloc/realloc/free)"

echo "==> [2/3] Compiling standalone ANSI C99 SIL daemon (using portable C99 tmwtypes shim)"
OUT_BIN="/tmp/fsw_sil_daemon_ci"
cc -O2 -std=c99 -Wall -Wextra \
  -Iembedded/codegen -Iembedded/portable_include \
  embedded/fsw_sil_daemon.c \
  embedded/codegen/fsw_adcs_step.c \
  embedded/codegen/fsw_adcs_step_data.c \
  embedded/codegen/fsw_adcs_step_initialize.c \
  embedded/codegen/fsw_adcs_step_terminate.c \
  embedded/codegen/mldivide.c \
  embedded/codegen/mrdivide_helper.c \
  -lm -o "$OUT_BIN"
echo "  [PASS] Compiled cleanly with -O2 -std=c99 -Wall -Wextra"

echo "==> [3/3] Running live 136-double -> 103-double ANSI C99 SIL daemon smoke test"
python3 - "$OUT_BIN" <<'PY'
import math, subprocess, sys

bin_path = sys.argv[1]
args = [0.0] * 136
args[1] = 0.1           # dt
args[2] = 1.0           # q_prev = [1, 0, 0, 0]
for i in range(9):
    args[12 + i * 10] = 1e-3
args[93:96] = [20.0, 5.0, -30.0]   # B_meas_uT
args[96:99] = [20.0, 5.0, -30.0]   # H_orb_uT
args[99] = 1.0; args[102] = 1.0; args[105] = 1.0
args[106] = 1.0; args[110] = 1.0   # ST valid
args[117] = 1.0                    # FDI enabled
args[118] = 1.0                    # q_target
args[121] = 2.0                    # Nadir mode
args[122] = 1.0                    # rate limit
args[123:127] = [2e-5, 2.2e-4, 1.2e-3, 1.5e-3]
args[127] = 2.5 * math.pi / 180.0
args[128] = 0.20
args[129] = 1e-3; args[130] = 15e-3
args[131:134] = [0.0021, 0.0020, 0.0019]
args[134] = 3.5; args[135] = 1e6

payload = " ".join(f"{x:.17g}" for x in args) + "\n"
proc = subprocess.run([bin_path], input=payload, text=True, capture_output=True, check=True)
lines = [l.strip() for l in proc.stdout.splitlines() if l.strip()]
assert len(lines) >= 1, f"Empty daemon output"
nums = [float(x) for x in lines[0].split()]
assert len(nums) == 104, f"Expected 104 values (103 outputs + c_us), got {len(nums)}"
vals = nums[:103]
c_us = nums[103]
assert all(math.isfinite(v) for v in vals), "Non-finite output detected from C99 FSW!"
q_norm = math.sqrt(sum(v * v for v in vals[:4]))
assert abs(q_norm - 1.0) < 1e-12, f"Unit quaternion norm violated: {q_norm}"
print(f"  [PASS] C99 SIL step OK: 103 finite outputs, ||q||={q_norm:.15f}, exec={c_us:.2f} us")
PY

rm -f "$OUT_BIN"
echo "ANSI C99 Flight Software & SIL gate PASSED."
