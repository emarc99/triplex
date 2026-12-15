# Triplex

**2oo3 Fault-Tolerant QNX SDP 8.0 Safety Computer for Autonomous Actuators — Stressed Live Under Radiation Bit-Flips**

> **Simulation & Scope Disclosure:** The 2D Clohessy-Wiltshire orbital rendezvous physics and RCS thruster plant (`drv-rcs` / `src/triplex_core.c`) are simulated. **The process isolation, multi-core lockstep IPC, priority preemption, `SCHED_SPORADIC` CPU containment, `/proc/<pid>/as` live RAM bit-flips, `SIGSEGV` crash detection, `2oo3` CRC-32C voting, and 56-byte live state-checkpoint scrubbing are 100% real multi-process OS behavior.** It is a reference safety-architecture implementation using a simulated plant — not flight- or medical-certified avionics.

![Triplex Live QNX SDP 8.0 Mission Control HUD](docs/mission_control_qnx8.png)

---

## Judge Quick-Start (60 Seconds / 3 Minutes / 15 Minutes)

- **60 Seconds (Evidence & Interactive Dashboard Preview):** Inspect captured QNX 8.0 benchmarks in [docs/QNX_TARGET_RESULTS.md](docs/QNX_TARGET_RESULTS.md), the decoded 298,648-event 4-core kernel timeline ([docs/kernel_trace_storm.svg](docs/kernel_trace_storm.svg)), or open [dashboard/index.html](dashboard/index.html) directly in any browser (zero-build in-browser 64-byte state replica activates automatically when `triplex-web` is not running).
- **3 Minutes (Linux / WSL2 Host Verification — No QNX SDP Required):** Run `make clean && make test` (`gcc -Werror`) to execute real multi-process `/proc/<pid>/mem` bit-flips, hardware `SIGSEGV`, `SEFI` timeouts, `1-Lane`/`1oo2` failures, and `3oo3` 24-hit soft-docking locally.
- **15 Minutes (Full QNX SDP 8.0 Target & Standalone Codelab):** Follow the build-along [Post-APS QNX 8.0 Codelab](codelab/post-aps-lockstep-qnx8.md) (submitted upstream as [qnx/codelabs#167](https://github.com/qnx/codelabs/pull/167)) with standalone minimal sources in [codelab/lab/](codelab/lab/) on a `4-vCPU x86_64` QEMU KVM target (live-verified target; C11 sources also cross-compile cleanly for `aarch64le`), or run `./image/build_and_boot_vm.sh` + `./evidence/run_qnx_campaign.sh 127.0.0.1 2222`.

---

## Why This Matters (Autonomous Actuators, Watchdogs, and `1oo2` Failures)

Autonomous actuators — from spacecraft Reaction Control Systems (RCS) and autonomous mobile robots (AMRs) to surgical and infusion actuators — share the same safety invariant: they must never hard-over under silent memory corruption. Here, the decoupled `triplex_guidance_step()` boundary is stressed against a 2D Clohessy-Wiltshire orbital docking plant on a 4-core COTS **QNX SDP 8.0** microkernel (used with NASA core Flight System / cFS). In Low Earth Orbit — especially through the **South Atlantic Anomaly (SAA)** — trapped protons cause **Single-Event Upsets (SEUs)** in DRAM:

1. **Silent Data Corruption (SDC):** Per Architectural Vulnerability Factor (AVF) research (Mukherjee et al., 2003), data-path bit-flips do not always crash execution or trip MMU traps. Flipping an IEEE-754 exponent bit inside a flight integrator (`double integ_x`) leaves the process alive and answering heartbeats in microseconds with a `±50.0 N` rail-saturated thruster hard-over (such as the `-50.0 N` rail saturation in our 1-lane collision capture) and 64-byte integrator state divergence — defeating heartbeats, watchdogs, and restart supervisors (`slm` / `plms`).
2. **Why Dual-Channel (`1oo2`) Fails Under Actuation:** Under IEC 61508 (Part 6) voting reliability models, `1oo2` lowers dangerous-failure probability by tripping whenever either channel diverges, at the cost of a higher Spurious Trip Rate (STR). When two channels return divergent thrust or state digests, a dual comparator **cannot identify which channel lied** — cutting thrusters during a 20-meter ISS proximity approach causes uncontrolled coasting into **collision**.

**Triplex** solves this on COTS multi-core hardware by running three identical control replicas in **separate MMU-isolated processes** pinned to dedicated cores (`CPU 1, 2, 3`), driven in parallel lockstep by a `SCHED_FIFO` priority-62 arbiter on `CPU 0` (`triplex-mgr`). Any silent math lie, runaway `SEFI` loop (where `SCHED_SPORADIC`'s `1.5 ms` budget demotes the lane from prio `55 → 12` to protect higher-priority threads while CPU 0's `5 ms` `TimerTimeout()` + `ClockId(pid, 1)` audit terminates and respawns it), or `SIGSEGV` pointer crash is **masked inside one control cycle with zero corrupted thruster outputs**, and the wounded replica is killed, respawned, and scrubbed back to `3oo3` lockstep using the 56-byte unanimous checkpoint.

---

## Architecture

```
                         CPU 0 (SCHED_FIFO 62)
  +------------------+   MsgSend / MsgReply    +---------------------------+
  |   drv-rcs        | <=====================> |       triplex-mgr         |
  | /dev/rcs/sensors |  secpol + ClientInfoExt | 100 Hz CLOCK_MONOTONIC    |
  | /dev/rcs/thruster|  (arbiter_t only!)      | 2oo3 CRC-32C Voter        |
  +------------------+                         | /dev/triplex/{state,ctl}  |
           ^                                   +----+--------+--------+----+
           | EPERM if rogue!                        |        |        |
  +--------+---------+        Back-to-back MsgReply |        |        | (parallel wakeup)
  |     seu-ray      |        (+5ms TimerTimeout)   v        v        v
  | /proc/<pid>/as   |-----(live XOR bit-flip)---> [L0]     [L1]     [L2]
  | sdc/sefi/crash   |                            CPU 1    CPU 2    CPU 3
  +------------------+                       triplex-lane (SCHED_SPORADIC 55->12)
```

### Zero-Cheat 64-Byte Radiation Target (`triplex_lane_state_t` in `include/triplex.h`)

`triplex_guidance_step()` contains **zero** `if (fault_injected)` branches. Every failure mode is triggered strictly by `seu-ray` flipping 1 bit in the running child process's `/proc/<pid>/as` (QNX 8.0) or `/proc/<pid>/mem` (Linux host verification):

| Offset | Field | SEU Mode (`seu-ray`) | Real Effect Without `Triplex` | Triplex `3oo3` Response |
|---|---|---|---|---|
| `+0x27` | `integ_x` (IEEE-754 exp MSB) | `XOR 0x40` (`sdc`) | `±50.0 N` rail-saturated hard-over + state `CRC-32C` divergence while alive (in standalone `codelab/lab`, flips `-10 N -> +50 N`) | `CRC-32C` mismatch -> `2oo3` masked in 1 cycle -> respawn & scrub |
| `+0x3B` | `filter_iters` (`4` -> `0x40000004`) | `XOR 0x40` (`sefi`) | 1B+ loop iterations burn CPU & hang | `SCHED_SPORADIC` demotes `55->12` after `1.5 ms`; `5 ms` `TimerTimeout` + `ClockId()` audits ~`5.36–5.64 ms` CPU burn on the idle worker core -> `2oo2` & scrub |
| `+0x35` | `guard_ptr` (bit 47) | `XOR 0x80` (`crash`) | Non-canonical pointer -> hardware `SIGSEGV` (verified live on `x86_64` QEMU) | `_PULSE_CODE_DISCONNECT` pulse -> `2oo2` masked -> respawn & scrub |

Because QNX executes PIE binaries under ASLR, `guard_ptr` points to a different virtual address in each process. `triplex_canonical_crc()` computes Castagnoli `CRC-32C` (`0x82F63B78`) strictly over the 56-byte deterministic physical state plus quantized millinewton thrust, excluding `guard_ptr`, and re-binds `guard_ptr` locally during `TRIPLEX_WORK_SCRUB`.

---

## QNX SDP 8.0 Technical Evidence

| QNX 8.0 Mechanism | File | Exact Symbols / Usage |
|---|---|---|
| Resource Manager & Security Policy Attach | [src/qnx/drv_rcs.c](src/qnx/drv_rcs.c), [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c) | `secpol_open()`, `secpol_resmgr_attach()` (with `resmgr_attach()` fallback), `iofunc_func_init()`, `MsgReply(..., _RESMGR_NOREPLY)` |
| Client Policy Type Verification | [src/qnx/drv_rcs.c](src/qnx/drv_rcs.c) | Enforces `TRIPLEX_ARBITER_TOKEN` + registered arbiter PID in the `--secpol=open` lab image, and enforces `ConnectClientInfoExt(_NTO_CLIENTINFO_GETTYPEID)` (`client_tid == arbiter_t` via `secpol_get_type_id(..., "arbiter_t")`) when booted with `TRIPLEX_SECPOL_MODE=secure` ([image/policy.txt](image/policy.txt)); rejects rogue writes with `EPERM` |
| Native Lockstep IPC & Pulses | [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c), [src/qnx/lane_worker.c](src/qnx/lane_worker.c) | `name_attach()`, `name_open()`, `MsgSend()`, `MsgReply()` simultaneous 3-core fan-out, `MsgReceive()`, `_PULSE_CODE_UNBLOCK`, `_PULSE_CODE_DISCONNECT`, `ConnectDetach()` |
| Post-APS 8.0 CPU Containment | [src/qnx/lane_worker.c](src/qnx/lane_worker.c), [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c) | `SchedSet(0, 0, SCHED_SPORADIC, &sp)` (`1.5 ms` budget demotes `55 -> 12`), paired with `5 ms` `TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, ...)` and `ClockId(pid, 1)` + `clock_gettime()` CPU burn audit |
| Multi-Core Pinning & Cycle Timing | [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c), [src/qnx/lane_worker.c](src/qnx/lane_worker.c) | `ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask)`, `timer_create(CLOCK_MONOTONIC, ...)`, `ClockCycles()`, `SYSPAGE_ENTRY(qtime)->cycles_per_sec` |
| Least-Privilege Capabilities & Policy | [image/policy.txt](image/policy.txt), [src/qnx/*.c](src/qnx/triplex_mgr.c) | `procmgr_ability(..., PROCMGR_AID_XPROCESS_QUERY, PROCMGR_AID_SETTYPEID, PROCMGR_AID_EOL)`, `secpol_posix_spawnattr_settypeid()`, `rcs_t`/`arbiter_t`/`lane_t`/`fault_t`/`web_t` policy |
| Procfs Memory Fault Injection | [src/qnx/seu_ray.c](src/qnx/seu_ray.c) | `open("/proc/<pid>/as", O_RDWR)`, `lseek()`, byte-level XOR mutation |
| Custom `mkqnximage` Boot & Codelab | [image/build_and_boot_vm.sh](image/build_and_boot_vm.sh), [codelab/post-aps-lockstep-qnx8.md](codelab/post-aps-lockstep-qnx8.md) | `image/snippets/system_files.custom`, `image/snippets/post_start.custom`, standalone 45-min QNX 8.0 Codelab ([qnx/codelabs#167](https://github.com/qnx/codelabs/pull/167)) |

---

## Build & Run

### 1. Host POSIX Multi-Process Verification (Linux / WSL2 — Works Immediately Without SDP)

Requires `gcc`, `make`, and `python3`:

```bash
make clean && make test
```

Run the interactive multi-process Mission Control demo locally:

```bash
./build/host/triplex-host-sim &
./build/host/triplex-web 8080 ./dashboard/index.html
# Open http://localhost:8080 in your browser (or run ./build/host/triplex-tui in another terminal)
```

### 2. QNX SDP 8.0 Target (`QEMU x86_64`, `qcc -Vgcc_ntox86_64`)

1. Install QNX SDP 8.0 (via QNX Software Center under QNX Everywhere) in Ubuntu 24.04 (or WSL2 with `sudo modprobe kvm_intel`).
2. Build QNX binaries and package the 4-vCPU `mkqnximage` VM:
   ```bash
   ./image/build_and_boot_vm.sh
   # Bridged networking (if virbr0 exists):
   cd ~/triplex-vm && mkqnximage --run
   # Or zero-bridge user-mode QEMU (works on WSL2 out of the box):
   cd ~/triplex-vm && qemu-system-x86_64 -smp 4 --enable-kvm --cpu host -m 1G \
     -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 \
     -netdev user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::8080-:8080 \
     -device virtio-net-pci,netdev=net0 \
     -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-pci,rng=rng0 \
     -kernel output/ifs.bin -nographic
   ```
3. Open `http://localhost:8080` in your browser (or `ssh -p 2222 root@127.0.0.1 /system/bin/triplex-tui`).
4. Capture full QNX 8.0 metrics & `.kev` kernel trace:
   ```bash
   ./evidence/run_qnx_campaign.sh 127.0.0.1 2222
   ```

### 3. Zero-Build Cloud Preview (Vercel / GitHub Pages)

[dashboard/index.html](dashboard/index.html) has zero npm/build dependencies. When served by `triplex-web` on QNX 8.0 or WSL2, it streams live C11 `/api/state` telemetry; when deployed as a static site (e.g., `vercel deploy` using [vercel.json](vercel.json), GitHub Pages, or opened directly via `file://`), it automatically activates an in-browser 64-byte `ArrayBuffer` + Castagnoli `CRC-32C` + Clohessy-Wiltshire RK2 simulation replica so reviewers can test `1-Lane`, `1oo2 Dual`, and `3oo3 Triplex` fault injection immediately.

---

## Predefined Evaluation Criteria & Verification Matrix

Engineering pass/fail gates defined prior to QNX 8.0 target benchmarking:

| Criterion | Pass Threshold | Measured QNX SDP 8.0 Result | Status |
|---|---|---|---|
| **Bit-exact mission invariance** | 24-hit storm `x` within `1 mm` of nominal (`|Δx| < 1 mm`) | Exact match (`0.0998 m`, `vx = -0.0448 m/s`, tick `3204`, `Δx = 0.0000 m`) | **PASS** |
| **Zero corrupt thruster output** | `0` outlier commands reach `/dev/rcs/thruster` under 24 SEUs | `29` corrupt replies masked in `2oo3` voter; `0` corrupt outputs applied | **PASS** |
| **Real-time deadline integrity** | `0` failed sensor/thruster I/Os (`missed_cycles = 0`) across nominal + 24-hit storm | `0` failed sensor/thruster I/Os (`missed_cycles = 0`; median loop period `11.74 ms` under nested WSL2 KVM vs. `10.0 ms` nominal target) | **PASS** |
| **Sub-cycle self-heal latency** | Worst-case kill + `posix_spawn` + 56 B scrub `< 10 ms` | **`1.62–5.43 ms`** (`last 1,622 µs`, `max 5,431 µs`), `27` PIDs (`24` respawns) | **PASS** |
| **Failure-mode baseline proof** | Real `/proc/<pid>/as` flip breaks `1-Lane` and `1oo2 Dual` | `1-Lane` `COLLISION` (`-2.2053 m/s`); `1oo2` `1OO2_ABORT` -> `COLLISION` | **PASS** |
| **CPU-0 preemption isolation** | `hog low` (`prio 9`) `< 1%` `<4 ms` spikes vs strong `hog high` (`prio 63`) separation | `hog low`: `0 / 1,000` (`0.0%`); `hog high`: `229 / 997` (`23.0%`) | **PASS** |
| **Zero-trust `drv-rcs` enforcement** | Non-arbiter write to `/dev/rcs/thruster` fails `EPERM` | `errno=1 (Operation not permitted)` enforced via arbiter token + PID in `--secpol=open` lab VM (`_NTO_CI_TYPE_ID` enforcement path compiled in `drv-rcs` & `image/policy.txt` for `--secpol=secure`) | **PASS** |

---

## Verified QNX SDP 8.0 Target Results (`QEMU x86_64` KVM, 4 vCPUs)

Captured live on **`QNX noname 8.0.0 2026/10/30-09:10:05EDT x86pc x86_64`** (`procnto-smp-instr` 2.8.0, 4 vCPUs KVM) — full report and raw artifacts in [docs/QNX_TARGET_RESULTS.md](docs/QNX_TARGET_RESULTS.md) and [docs/artifacts/storm.kev](docs/artifacts/storm.kev):

| Scenario (Live QNX 8.0 Target) | Outcome | Range `x` (m) | Velocity `vx` (m/s) | Real `/proc/<pid>/as` SEUs | Self-Heals | Failed I/O Cycles |
|---|---|---:|---:|---:|---:|---:|
| 1. Nominal `3oo3` | **`DOCKED`** (`32.04 s`) | `0.0998` | `-0.0448` | `0` | `0` | **`0`** |
| 2. `1-Lane` + 1 SDC Flip (`0xbf -> 0xff`) | **`COLLISION`** (`15.57 s`) | `0.0969` | **`-2.2053`** | `1` | `0` | `0` |
| 3. `1oo2 Dual` + 1 SDC Flip (`0xbf -> 0xff`) | **`COLLISION`** (`1OO2_ABORT`) | `0.0990` | `-0.6077` | `1` | `0` | `0` |
| 4. `3oo3 Triplex` + 24-Hit SAA Storm + `tracelogger` | **`DOCKED`** (`32.04 s`) | **`0.0998`** | **`-0.0448`** | **`24/24`** | **`25`** (`1.62–5.43 ms`) | **`0`** |

> **Artifact Notes:** `missed_cycles = 0` counts `0` failed sensor/thruster I/Os and `0` dropped control steps (`cycle_us p50 = p99 = max = 11,739 µs` under nested WSL2 KVM vs. `10.0 ms` nominal period). In Scenario 2 (`s2_single_fail.json`), the `+0x27` SDC flip drives the `-50.0 N` rail into `-2.2053 m/s` collision; in Scenario 4 (`s4_triplex_storm.json`), `2oo3` `CRC-32C` voting catches the corrupted integrator state during early `-50.0 N` braking (`29` masked replies) before deceleration, while `codelab/lab` explicitly demonstrates a mid-regime `raw=+50000 mN != majority=-10000 mN` vote.

- **Kernel Trace Proof (`docs/artifacts/storm.kev`, 5.6 MB, 298,648 events):** Confirmed `27` unique `triplex-lane` PIDs across the 6 s storm (`24` live respawns), SMP pinning (`triplex-mgr` 5,361 runs on CPU 0; `triplex-lane` across CPUs 1/2/3), `25` `SCHED_SET` (`SCHED_SPORADIC` prio 55) calls, `13` `CLOCK_ID` (`ClockId(pid, 1)`) calls, and `10` QNX `dumper` `#GP -> SIGSEGV` core events.
- **Security Enforcement (`/dev/rcs/thruster` & Derived Spawn Types):** `on -T rcs_t` (`type_id=26`), `on -T arbiter_t` (`type_id=27`), and `secpol_posix_spawnattr_settypeid()` child transitions (`arbiter_t__lane` / `lane_t`, `web_t__fault` / `fault_t`) record all 5 live secpol types in `/dev/secpolgenerate/policy`. In the `--secpol=open` lab VM (chosen so `seu-ray` can mutate child `/proc/<pid>/as` pages), `drv-rcs` rejects `/system/bin/seu-ray rogue` with `errno=1 (Operation not permitted)` via `TRIPLEX_ARBITER_TOKEN` + authorized PID enforcement; booting with `TRIPLEX_SECPOL_MODE=secure` enables kernel `_NTO_CI_TYPE_ID` enforcement (`arbiter_t`).

![QNX SDP 8.0 4-Core Kernel Trace Timeline (storm.kev)](docs/kernel_trace_storm.svg)

## Verified Host POSIX Multi-Process Test Results (WSL2 Ubuntu 24.04)

> **Note:** The secondary measurements below were captured on the **Host POSIX Multi-Process Verification harness** (`make test`, real forked child processes + real `/proc/<pid>/mem` bit-flips) so anyone without a QNX SDP installation can still verify the deterministic core and bit-flip invariants locally.

- **ABI & CRC-32C Check:** `sizeof(triplex_lane_state_t) == 64`, `triplex_crc32c("123456789", 9) == 0xE3069283`, ASLR pointer invariance verified.
- **Direct `/proc/<pid>/mem` Fault Proofs:**
  - `guard_ptr` bit-47 flip (`+0x35 ^= 0x80`) -> genuine OS `SIGSEGV` (`WTERMSIG == 11`).
  - `filter_iters` MSB flip (`+0x3B ^= 0x40`) -> child remains alive spinning past `5 ms` (`waitpid(..., WNOHANG) == 0`).
- **Nominal `3oo3` Approach:** Soft-docked at `t = 32.04 s` (`x = 0.100 m`, `vx = -0.045 m/s`).
- **Baseline `1-Lane` + Single SDC Bit-Flip:** Failed docking (`phase = COLLISION`, `x = 0.08 m`).
- **Baseline `1oo2 Dual` + Single SDC Bit-Flip:** Aborted thrusters (`abort_latched = true`) and collided (`phase = COLLISION`, `x = 0.10 m`, `vx = -0.51 m/s`).
- **Triplex `3oo3` + 24-Hit South Atlantic Anomaly Storm (`8 SDC + 16 SEFI/SIGSEGV`):**
  - **Outcome:** `PHASE_DOCKED` (`x = 0.100 m`, `vx = -0.045 m/s`)
  - **Missed 100 Hz Cycles:** `0`
  - **Self-Heals Completed:** `24 / 24` (max host process respawn + state scrub latency: `8,225 us` / `8.23 ms`)

---

## Limitations, Threat Boundaries & Non-Goals

Documenting explicitly where Triplex guarantees break or fall outside prototype scope:

1. **Simultaneous 2-of-3 Upset Within One 10 ms Window:** If cosmic rays corrupt two different replicas in the *same* cycle before the `1.62–5.43 ms` respawn-and-scrub finishes, `2oo3` cannot establish majority agreement and asserts a safe thruster cutoff (`0 N`) rather than masking cleanly.
2. **CPU-0 Arbiter (`triplex-mgr`) Single Point of Failure:** Triplex hardens the three compute lanes in software; an undetected SEU inside `triplex-mgr`'s own address space or `/dev/rcs/thruster` sits outside the 3-lane voting boundary and requires hardware ECC DRAM + an external hardware watchdog in flight.
3. **Microkernel & Hypervisor Faults:** Upsets inside `procnto-smp-instr` kernel text/page tables or the host KVM hypervisor sit outside user-space process TMR.
4. **`--secpol=open` Lab Mode vs. `--secpol=secure` Deployment:** The evidence VM boots with `--secpol=open --secure-procfs=no` (`image/build_and_boot_vm.sh`) so `seu-ray` can freely mutate live child `/proc/<pid>/as` pages while `drv-rcs` enforces `TRIPLEX_ARBITER_TOKEN` and the authorized arbiter PID. Production images boot with `TRIPLEX_SECPOL_MODE=secure` (`image/policy.txt`) so `_NTO_CI_TYPE_ID` enforcement (`arbiter_t = 27`) is mandatory inside QNX `secpol`.
5. **Nested-KVM Timer Granularity:** Running QEMU inside WSL2 KVM adds ~`1.7 ms` hypervisor timer coalescing (`11.7 ms` storm median vs. `10.0 ms` nominal `CLOCK_MONOTONIC` target period); bare-metal QNX 8.0 targets eliminate nested hypervisor jitter.

---

## Beyond the Demo: Path to Production (Spaceflight, Robotics & Medical)

Because process lifecycle, IPC lockstep, and physics are strictly decoupled behind a pure C11 boundary (`triplex_guidance_step()` in [src/triplex_core.c](src/triplex_core.c)), **Triplex graduates beyond this orbital demo via three direct steps**:

- **Drop-In Control Law Reuse:** Swap the Clohessy-Wiltshire docking controller for a **NASA cFS** (`cFE`/`OSAL`) guidance app, an autonomous mobile robot (AMR) velocity controller, or a surgical/medical infusion control loop without rewriting `triplex-mgr` or `drv-rcs`.
- **ARM64 Build Support:** Cross-compiles cleanly with `make qnx QNX_ARCH=gcc_ntoaarch64le` (`0` warnings; live runtime verified on `4-vCPU x86_64` QEMU KVM, ready for ARM64 hardware verification on Raspberry Pi 5, NXP i.MX8, or Qualcomm Snapdragon Ride targets running QNX SDP 8.0).
- **Flight Hardening:** Pair `TRIPLEX_SECPOL_MODE=secure` (`image/policy.txt`) with ECC DRAM and an external hardware watchdog supervising `triplex-mgr` on CPU 0.

---

## Technical References

1. **BlackBerry QNX SDP 8.0 Documentation** (`https://www.qnx.com/developers/docs/8.0/`) — Discontinuation of Adaptive Partitioning Scheduler (APS) in OS 8.0; `SCHED_SPORADIC`; `ClockId()` / `clock_getcpuclockid()`; `secpol_resmgr_attach()`; `secpol_posix_spawnattr_settypeid()`; `ConnectClientInfoExt()`.
2. **NASA core Flight System (cFS)** (`https://github.com/nasa/cFS`) — Open-source `cFE`, `OSAL`, and Health & Safety (`HS`) architecture deployed on RTOS targets including QNX.
3. **IEC 61508 (Part 6)** — Functional safety voting reliability models contrasting `1oo2` (dangerous-failure reduction vs. Spurious Trip Rate) and `2oo3` consensus architectures.
4. **W. H. Clohessy & R. S. Wiltshire (1960)** — *"Terminal Guidance System for Satellite Rendezvous,"* *Journal of the Aerospace Sciences*, Vol. 27, No. 9 (linearized Hill/CW proximity dynamics).
5. **G. Castagnoli, S. Braeuer & M. Herrmann (1993)** — *"Optimization of Cyclic Redundancy-Check Codes with 24 and 32 Parity Bits,"* *IEEE Transactions on Communications*, Vol. 41, No. 6 (`CRC-32C` generator `0x1EDC6F41` / `0x82F63B78`).
6. **S. S. Mukherjee, C. T. Weaver, J. S. Emer, S. K. Reinhardt & T. M. Austin (2003)** — *"A Systematic Methodology to Compute the Architectural Vulnerability Factors for a High-Performance Microprocessor,"* *IEEE/ACM MICRO* (AVF and Silent Data Corruption analysis).
7. **G. A. Reis, J. T.-Y. Chang, N. Vachharajani, R. Rangan & D. I. August (2005)** — *"SWIFT: Software Implemented Fault Tolerance,"* *IEEE/ACM CGO*.

---

## License

MIT — see [LICENSE](LICENSE).
