# Triplex

**Software-Implemented Radiation Hardening & Silent-Corruption Self-Healing Flight Computer on QNX SDP 8.0**

> **Simulation & Scope Disclosure:** The 2D Clohessy-Wiltshire orbital rendezvous physics and RCS thruster plant (`drv-rcs` / `src/triplex_core.c`) are simulated. **The process isolation, multi-core lockstep IPC, priority preemption, `SCHED_SPORADIC` CPU containment, `/proc/<pid>/as` live RAM bit-flips, `SIGSEGV` crash detection, `2oo3` CRC-32C voting, and 56-byte live state-checkpoint scrubbing are 100% real multi-process OS behavior.** This is a research/hackathon prototype — not flight-certified avionics.

![Triplex Live QNX SDP 8.0 Mission Control HUD](docs/mission_control_qnx8.png)

---

## Why This Matters (Why Watchdogs and `1oo2` Fail in Orbit)

Commercial NewSpace vehicles are moving from $200,000 rad-hard `RAD750` CPUs to multi-core COTS processors running real-time microkernels such as **QNX SDP 8.0** (used in NASA core Flight System / cFS). In Low Earth Orbit — especially through the **South Atlantic Anomaly (SAA)** — trapped protons cause **Single-Event Upsets (SEUs)** in DRAM:

1. **Silent Data Corruption (SDC, ~70% of SEUs):** A cosmic ray flips an exponent bit inside a flight integrator (`double integ_x`). The process **does not crash** and **does not miss its heartbeat** — it replies in microseconds with `+50.0 N` full thruster hard-over, defeating heartbeats, watchdogs, and restart supervisors (`slm` / `plms`).
2. **Why Dual-Channel (`1oo2`) Fails at Docking:** When two channels disagree (`-10.0 N` vs `+50.0 N`), a dual voter knows a fault happened but **cannot identify which channel lied**. Cutting thrusters during a 20-meter ISS approach causes uncontrolled coasting into **collision**.

**Triplex** solves this on COTS multi-core hardware by running three identical guidance replicas in **separate MMU-isolated processes** pinned to dedicated cores (`CPU 1, 2, 3`), driven in parallel lockstep by a `SCHED_FIFO` priority-62 arbiter on `CPU 0` (`triplex-mgr`). Any silent math lie, runaway `SEFI` loop (`SCHED_SPORADIC` + `ClockId`), or `SIGSEGV` pointer crash is **masked inside one 10 ms cycle with zero corrupted thruster outputs**, and the wounded replica is killed, respawned, and scrubbed back to `3oo3` lockstep using the 56-byte unanimous checkpoint.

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
| `+0x27` | `integ_x` (IEEE-754 exp MSB) | `XOR 0x40` (`sdc`) | `+50.0 N` silent hard-over while alive | `CRC-32C` mismatch -> `2oo3` masked in 1 cycle -> respawn & scrub |
| `+0x3B` | `filter_iters` (`4` -> `0x40000004`) | `XOR 0x40` (`sefi`) | 1B+ loop iterations burn CPU & hang | `SCHED_SPORADIC` demotes `55->12` at 1.5 ms; `ClockId()` audits burn; `TimerTimeout` -> `2oo2` & scrub |
| `+0x35` | `guard_ptr` (bit 47) | `XOR 0x80` (`crash`) | Non-canonical pointer -> hardware `SIGSEGV` | `_PULSE_CODE_DISCONNECT` pulse -> `2oo2` masked -> respawn & scrub |

Because QNX executes PIE binaries under ASLR, `guard_ptr` points to a different virtual address in each process. `triplex_canonical_crc()` computes Castagnoli `CRC-32C` (`0x82F63B78`) strictly over the 56-byte deterministic physical state plus quantized millinewton thrust, excluding `guard_ptr`, and re-binds `guard_ptr` locally during `TRIPLEX_WORK_SCRUB`.

---

## QNX SDP 8.0 Technical Evidence

| QNX 8.0 Mechanism | File | Exact Symbols / Usage |
|---|---|---|
| Resource Manager & Security Policy Attach | [src/qnx/drv_rcs.c](src/qnx/drv_rcs.c), [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c) | `secpol_open()`, `secpol_resmgr_attach()` (with `resmgr_attach()` fallback), `iofunc_func_init()`, `MsgReply(..., _RESMGR_NOREPLY)` |
| Client Policy Type Verification | [src/qnx/drv_rcs.c](src/qnx/drv_rcs.c) | `secpol_get_type_id(..., "arbiter_t")`, `ConnectClientInfoExt(..., _NTO_CLIENTINFO_GETGROUPS \| _NTO_CLIENTINFO_GETTYPEID)`, `on -T rcs_t/arbiter_t/web_t`, rejects rogue `/dev/rcs/thruster` writes with `EPERM` |
| Native Lockstep IPC & Pulses | [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c), [src/qnx/lane_worker.c](src/qnx/lane_worker.c) | `name_attach()`, `name_open()`, `MsgSend()`, `MsgReply()` simultaneous 3-core fan-out, `MsgReceive()`, `_PULSE_CODE_UNBLOCK`, `_PULSE_CODE_DISCONNECT`, `ConnectDetach()` |
| Post-APS 8.0 CPU Containment | [src/qnx/lane_worker.c](src/qnx/lane_worker.c), [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c) | `SchedSet(0, 0, SCHED_SPORADIC, &sp)` (`1.5 ms` budget / `10 ms` period, `55 -> 12`), `ClockId(pid, 1)` + `clock_gettime()`, `TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, ...)` |
| Multi-Core Pinning & Cycle Timing | [src/qnx/triplex_mgr.c](src/qnx/triplex_mgr.c), [src/qnx/lane_worker.c](src/qnx/lane_worker.c) | `ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask)`, `timer_create(CLOCK_MONOTONIC, ...)`, `ClockCycles()`, `SYSPAGE_ENTRY(qtime)->cycles_per_sec` |
| Least-Privilege Capabilities & Policy | [image/policy.txt](image/policy.txt), [src/qnx/*.c](src/qnx/triplex_mgr.c) | `procmgr_ability(..., PROCMGR_AID_XPROCESS_QUERY, PROCMGR_AID_SETTYPEID, PROCMGR_AID_EOL)`, `secpol_posix_spawnattr_settypeid()`, `rcs_t`/`arbiter_t`/`lane_t`/`fault_t`/`web_t` policy |
| Procfs Memory Fault Injection | [src/qnx/seu_ray.c](src/qnx/seu_ray.c) | `open("/proc/<pid>/as", O_RDWR)`, `lseek()`, byte-level XOR mutation |
| Custom `mkqnximage` Boot & Codelab | [image/build_and_boot_vm.sh](image/build_and_boot_vm.sh), [codelab/post-aps-lockstep-qnx8.md](codelab/post-aps-lockstep-qnx8.md) | `image/snippets/system_files.custom`, `image/snippets/post_start.custom`, standalone 45-min QNX 8.0 Codelab |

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

## Verified QNX SDP 8.0 Target Results (`QEMU x86_64` KVM, 4 vCPUs)

Captured live on **`QNX noname 8.0.0 2026/10/30-09:10:05EDT x86pc x86_64`** (`procnto-smp-instr` 2.8.0, 4 vCPUs KVM) — full report and raw artifacts in [docs/QNX_TARGET_RESULTS.md](docs/QNX_TARGET_RESULTS.md) and [docs/artifacts/storm.kev](docs/artifacts/storm.kev):

| Scenario (Live QNX 8.0 Target) | Outcome | Range `x` (m) | Velocity `vx` (m/s) | Real `/proc/<pid>/as` SEUs | Self-Heals | Missed Cycles |
|---|---|---:|---:|---:|---:|---:|
| 1. Nominal `3oo3` | **`DOCKED`** (`32.04 s`) | `0.0998` | `-0.0448` | `0` | `0` | **`0`** |
| 2. `1-Lane` + 1 SDC Flip (`0xbf -> 0xff`) | **`COLLISION`** (`15.57 s`) | `0.0969` | **`-2.2053`** | `1` | `0` | `0` |
| 3. `1oo2 Dual` + 1 SDC Flip (`0xbf -> 0xff`) | **`COLLISION`** (`1OO2_ABORT`) | `0.0990` | `-0.6077` | `1` | `0` | `0` |
| 4. `3oo3 Triplex` + 24-Hit SAA Storm + `tracelogger` | **`DOCKED`** (`32.04 s`) | **`0.0998`** | **`-0.0448`** | **`24/24`** | **`25`** (`1.62–5.43 ms`) | **`0`** |

- **Kernel Trace Proof (`docs/artifacts/storm.kev`, 5.6 MB, 298,648 events):** Confirmed `27` unique `triplex-lane` PIDs across the 6 s storm (`24` live respawns), SMP pinning (`triplex-mgr` 5,361 runs on CPU 0; `triplex-lane` across CPUs 1/2/3), `25` `SCHED_SET` (`SCHED_SPORADIC` prio 55) calls, `13` `CLOCK_ID` (`ClockId(pid, 1)`) calls, and `10` QNX `dumper` `#GP -> SIGSEGV` core events.
- **Security Enforcement (`/dev/rcs/thruster` & Derived Spawn Types):** `on -T rcs_t` (`type_id=26`), `on -T arbiter_t` (`type_id=27`), `secpol_posix_spawnattr_settypeid()` child transitions (`arbiter_t__lane` / `lane_t`, `web_t__fault` / `fault_t`), and `/system/bin/seu-ray rogue` rejected with `errno=1 (Operation not permitted)`.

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

## License

MIT — see [LICENSE](LICENSE).
