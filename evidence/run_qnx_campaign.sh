#!/usr/bin/env bash
set -euo pipefail

# Automated QNX 8.0 target evidence campaign against a live QEMU VM.
# Captures uname/pidin, runs all 5 scenarios (Nominal, 1-Lane, 1oo2, 3oo3 Storm +
# tracelogger .kev, Rogue + CPU Hog contrast), and writes docs/QNX_TARGET_RESULTS.md.

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VM_DIR="${TRIPLEX_VM_DIR:-$HOME/triplex-vm}"
OUT_DIR="$REPO_DIR/docs/artifacts"
REPORT="$REPO_DIR/docs/QNX_TARGET_RESULTS.md"

VM_IP="${1:-}"
SSH_PORT="${QNX_SSH_PORT:-22}"
if [ -z "$VM_IP" ] && [ -d "$VM_DIR" ]; then
    VM_IP="$(cd "$VM_DIR" && mkqnximage --getip 2>/dev/null | tr -d '\r\n' || true)"
fi
if [ -z "$VM_IP" ]; then
    echo "Usage: $0 <qnx-vm-ip> [ssh-port]" >&2
    exit 1
fi
if [ -n "${2:-}" ]; then
    SSH_PORT="$2"
elif [ "$VM_IP" = "127.0.0.1" ] || [ "$VM_IP" = "localhost" ]; then
    SSH_PORT="${QNX_SSH_PORT:-2222}"
fi

SSH_OPTS=(-o StrictHostKeyChecking=no -o ConnectTimeout=5 -p "$SSH_PORT")
SCP_OPTS=(-o StrictHostKeyChecking=no -o ConnectTimeout=5 -P "$SSH_PORT")
qnx_ssh() { ssh "${SSH_OPTS[@]}" "root@$VM_IP" "$@"; }

mkdir -p "$OUT_DIR"

echo "[evidence] Target VM IP: $VM_IP"
UNAME_STR="$(qnx_ssh 'uname -a')"
PIDIN_INFO="$(qnx_ssh 'pidin info')"

wait_terminal() {
    local max_s="${1:-55}"
    for ((t=0; t<max_s; t++)); do
        if qnx_ssh 'cat /dev/triplex/state' | grep -q '"phase":[12]'; then
            return 0
        fi
        sleep 1
    done
}

echo "[evidence] Scenario 1: Nominal 3oo3 docking..."
qnx_ssh 'echo "mode triplex" > /dev/triplex/ctl'
wait_terminal 55
qnx_ssh 'cat /dev/triplex/state' > "$OUT_DIR/s1_nominal.json"

echo "[evidence] Scenario 2: 1-Lane + real /proc/<pid>/as SDC bit-flip..."
qnx_ssh 'echo "mode single" > /dev/triplex/ctl; sleep 2; /system/bin/seu-ray sdc 0'
wait_terminal 35
qnx_ssh 'cat /dev/triplex/state' > "$OUT_DIR/s2_single_fail.json"

echo "[evidence] Scenario 3: 1oo2 Dual + real /proc/<pid>/as SDC bit-flip..."
qnx_ssh 'echo "mode dual" > /dev/triplex/ctl; sleep 2; /system/bin/seu-ray sdc 1'
wait_terminal 45
qnx_ssh 'cat /dev/triplex/state' > "$OUT_DIR/s3_dual_abort.json"

echo "[evidence] Scenario 4: 3oo3 Triplex 24-hit SAA Radiation Storm + tracelogger (.kev)..."
qnx_ssh 'echo "mode triplex" > /dev/triplex/ctl; sleep 1'
qnx_ssh 'tracelogger -s 6 -f /data/triplex/storm.kev & TL_PID=$!; /system/bin/seu-ray storm 24 180; wait $TL_PID || true' \
    | tee "$OUT_DIR/s4_storm_console.log"
wait_terminal 55
qnx_ssh 'cat /dev/triplex/state' > "$OUT_DIR/s4_triplex_storm.json"
scp "${SCP_OPTS[@]}" "root@$VM_IP:/data/triplex/storm.kev" "$OUT_DIR/storm.kev" || true

echo "[evidence] Scenario 5: Rogue thruster write & CPU 0 Hog prio 9 vs 63 contrast..."
ROGUE_OUT="$(qnx_ssh '/system/bin/seu-ray rogue')"
qnx_ssh 'echo "hog off" > /dev/triplex/ctl; sleep 0.3; echo "hog low" > /dev/triplex/ctl; sleep 10; cat /dev/triplex/state' > "$OUT_DIR/s5_hog_low.json"
qnx_ssh 'echo "hog off" > /dev/triplex/ctl; sleep 0.3; echo "hog high" > /dev/triplex/ctl; sleep 10; cat /dev/triplex/state' > "$OUT_DIR/s5_hog_high.json"
qnx_ssh 'echo "hog off" > /dev/triplex/ctl; echo "mode triplex" > /dev/triplex/ctl'

python3 - "$OUT_DIR" "$REPORT" "$UNAME_STR" "$ROGUE_OUT" <<'PYEOF'
import json, sys, pathlib

out_dir = pathlib.Path(sys.argv[1])
report_path = pathlib.Path(sys.argv[2])
uname_str = sys.argv[3].strip()
rogue_out = sys.argv[4].strip()

def load(name):
    return json.loads((out_dir / name).read_text())

s1 = load("s1_nominal.json")
s2 = load("s2_single_fail.json")
s3 = load("s3_dual_abort.json")
s4 = load("s4_triplex_storm.json")
hl = load("s5_hog_low.json")
hh = load("s5_hog_high.json")

md = f"""# Triplex — Captured QNX SDP 8.0 QEMU Target Results

**Target (`uname -a`):** `{uname_str}`

## Scenario Matrix (Live QNX 8.0 Execution)

| Scenario | Final Phase | Range `x` (m) | Velocity `vx` (m/s) | SEUs | Heals | Corrupt Masked | Missed Cycles | Last / Max Heal (us) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1. Nominal `3oo3` | `{s1['plant']['phase_name']}` | {s1['plant']['x_m']:.3f} | {s1['plant']['vx_mps']:.3f} | {s1['counters']['total_seus']} | {s1['counters']['total_heals']} | {s1['counters']['corrupted_prevented']} | {s1['counters']['missed_cycles']} | {s1['counters']['last_heal_us']} / {s1['counters']['max_heal_us']} |
| 2. `1-Lane` + SDC Flip | `{s2['plant']['phase_name']}` | {s2['plant']['x_m']:.3f} | {s2['plant']['vx_mps']:.3f} | {s2['counters']['total_seus']} | {s2['counters']['total_heals']} | {s2['counters']['corrupted_prevented']} | {s2['counters']['missed_cycles']} | - |
| 3. `1oo2 Dual` + SDC Flip | `{s3['plant']['phase_name']}` | {s3['plant']['x_m']:.3f} | {s3['plant']['vx_mps']:.3f} | {s3['counters']['total_seus']} | {s3['counters']['total_heals']} | {s3['counters']['corrupted_prevented']} | {s3['counters']['missed_cycles']} | - |
| 4. `3oo3 Triplex` + 24-Hit SAA Storm | `{s4['plant']['phase_name']}` | {s4['plant']['x_m']:.3f} | {s4['plant']['vx_mps']:.3f} | {s4['counters']['total_seus']} | {s4['counters']['total_heals']} | {s4['counters']['corrupted_prevented']} | {s4['counters']['missed_cycles']} | {s4['counters']['last_heal_us']} / {s4['counters']['max_heal_us']} |

## Priority Contention Contrast (CPU 0, Arbiter Prio 62)

| Workload on CPU 0 | Cycle p50 (us) | Cycle p99 (us) | Cycle Max (us) |
|---|---:|---:|---:|
| `hog low` (`SCHED_FIFO` prio 10 spin) | {hl['cycle_us']['p50']} | {hl['cycle_us']['p99']} | {hl['cycle_us']['max']} |
| `hog high` (`SCHED_FIFO` prio 63 burst) | {hh['cycle_us']['p50']} | {hh['cycle_us']['p99']} | {hh['cycle_us']['max']} |

## Security Policy & Resource Manager Authorization

- Rogue output: `{rogue_out}`
- Unauthorized thruster writes recorded by `/dev/rcs/thruster`: `{hh['plant']['unauthorized_writes']}`
- Kernel trace captured: `docs/artifacts/storm.kev` (open in VS Code QNX System Profiler or inspect with `traceprinter -f docs/artifacts/storm.kev`).
"""
report_path.write_text(md)
print(f"[evidence] Wrote {report_path}")
PYEOF
