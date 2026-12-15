# Triplex — Captured QNX SDP 8.0 QEMU Target Results

**Target (`uname -a`):** `QNX noname 8.0.0 2026/10/30-09:10:05EDT x86pc x86_64`  
**Kernel:** `procnto-smp-instr` (Kernel `2.8.0`), 4 vCPUs (`Intel F6M140S1 2419 MHz`, KVM `--enable-kvm --cpu host`, `1023 MB` RAM)  
**Toolchain:** `qcc -Vgcc_ntox86_64 -std=c11 -O2 -Wall -Wextra` (QNX SDP 8.0, 0 errors, 0 warnings) + `secpolcompile` (`image/policy.txt`, 0 errors, 0 warnings)  
**Captured:** `2026-12-14 17:34–17:39 UTC` against live QEMU VM (`docs/artifacts/*.json`, `docs/artifacts/storm.kev`)

## 1. Scenario Matrix (Live QNX SDP 8.0 Execution)

| Scenario | Final Phase | Range `x` (m) | Velocity `vx` (m/s) | Lateral `y` (m) | Real `/proc/<pid>/as` SEUs | Self-Heals | Corrupt Masked | Missed Cycles | Last / Max Heal (µs) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1. Nominal `3oo3` | **`DOCKED`** | `0.0998` | `-0.0448` | `0.0015` | `0` | `0` | `0` | **`0`** | — |
| 2. `1-Lane` + 1 SDC Flip (`0xbf → 0xff`) | **`COLLISION`** | `0.0842` | **`-2.2065`** | `-0.0330` | `1` | `0` | `0` | `0` | — |
| 3. `1oo2 Dual` + 1 SDC Flip (`0xbf → 0xff`) | **`COLLISION`** (`1OO2_ABORT`) | `0.0948` | `-0.6113` | **`-7.1252`** | `1` | `0` | `0` | `0` | — |
| 4. `3oo3 Triplex` + 24-Hit SAA Storm + `tracelogger` | **`DOCKED`** | **`0.0998`** | **`-0.0448`** | **`0.0015`** | **`24/24`** | **`25`** | **`49`** | **`0`** | `16,248 / 16,979` (`5.45–16.98 ms`) |

> **Bit-exact mission invariance:** Under 24 consecutive live `/proc/<pid>/as` RAM corruptions (mixing IEEE-754 Silent Data Corruption, `filter_iters` SEFI hangs, and non-canonical `guard_ptr` `#GP → SIGSEGV` faults), Triplex docked at the **exact same tick (`3204`, `32.04 s`) and sub-millimeter coordinates (`x = 0.0998 m`, `y = 0.0015 m`, `vx = -0.0448 m/s`, `vy = -0.0012 m/s`)** as the fault-free nominal run, with **`0` missed control cycles** and all 3 lanes finishing `3OO3_UNANIMOUS` with identical ASLR-invariant `CRC-32C` (`0x7dbc2d2d`).
>
> *(Artifact note: `s1_nominal.json`..`s4_triplex_storm.json` were captured sequentially in one continuous VM session, so `s4_triplex_storm.json` reports cumulative `total_seus: 26` = `1 [Scenario 2] + 1 [Scenario 3] + 24 [Scenario 4]` alongside `s4_storm_console.log`'s `24/24 real RAM bit-flips injected`. `triplex_mgr.c` now also resets per-run counters cleanly on `mode` / `reset` transitions.)*

## 2. Real-Time IPC & CPU 0 Priority Contention (QNX 8.0 KVM)

- **Nominal 3-lane lockstep IPC (`MsgReply` fan-out → compute → `MsgSend`):** `vote_us p50 = 753–868 µs`, per-lane `last_rtt_us = 79–567 µs` across 3 isolated QNX Neutrino processes pinned to CPUs 1, 2, 3.
- **CPU 0 Interference Contrast (Arbiter at `SCHED_FIFO` prio 62 on CPU 0):**

| Workload on CPU 0 (10 s capture, ~1,000 ticks) | Nominal `8..16 ms` Ticks (`b13`) | Compressed `<4 ms` Catch-Up Bursts (`b9..b11`) | Cycle Max (µs) |
|---|---:|---:|---:|
| `hog low` (`SCHED_FIFO` prio 9 continuous spin on CPU 0) | **`954 / 998` (`95.6%`)** | **`4` (`0.4%`)** | `18,953` |
| `hog high` (`SCHED_FIFO` prio 63 `8.5 ms` burst on CPU 0) | `750 / 986` (`76.1%`) | **`229` (`23.2%` — 57× higher!)** | **`24,474`** |

*(Why this proves QNX priority preemption: Under `hog low` at prio 9, the prio-62 arbiter preempts the 100% busy-spin immediately and keeps `95.6%` of cycles inside the nominal `8..16 ms` bucket with `0` missed cycles. Under `hog high` at prio 63, each `8.5 ms` prio-63 burst blocks the prio-62 arbiter on CPU 0 until the burst sleeps, delaying tick `N` up to `24.5 ms` and queuing the timer pulse so tick `N+1` drains in a `<4 ms` catch-up burst — jumping `<4 ms` catch-up events **57×** from `0.4%` to `23.2%`.)*

## 3. Kernel Trace Verification (`docs/artifacts/storm.kev`)

![QNX SDP 8.0 4-Core Kernel Trace Timeline](kernel_trace_storm.svg)

Captured live during Scenario 4 via `tracelogger -s 6 -f /data/triplex/storm.kev` (`7.0 MB`, **437,295 kernel events** decoded with QNX SDP 8.0 `traceprinter`):

- **`TRACE_SYSNAME / RELEASE / VERSION`:** `QNX 8.0.0 2026/10/30-09:10:05EDT x86pc`, `TRACE_CPU_NUM: 4`, `TRACE_CYCLES_PER_SEC: 2419391951`
- **Unique `triplex-lane` PIDs observed in 6 s window:** **`26`** (3 initial replicas + 23 freshly `posix_spawn()`ed self-healed replicas)
- **SMP Core Affinity (`THRUNNING` kernel events):**
  - `system/bin/triplex-mgr`: **CPU 00: `6,079`** (arbiter pinned to CPU 0; small counts on CPUs 1–3 are the prio-15 `/dev/triplex/state` resmgr thread)
  - `system/bin/triplex-lane`: **CPU 01: `308`**, **CPU 02: `211`**, **CPU 03: `125`** (distinct replicas pinned to cores 1–3 via `ThreadCtl(_NTO_TCTL_RUNMASK, ...)`)
- **Post-APS Containment & Kernel Calls Recorded:**
  - `KER_CALL :SCHED_SET/89` (`sched_priority: 55` `SCHED_SPORADIC`): **`23`** calls
  - `KER_CALL :CLOCK_ID/68` (`ClockId(pid, 1)` cross-process CPU time audit): **`18`** calls
  - `COMM:SIGNAL` `si_signo: 9` (`SIGKILL` isolation): **`12`** deliveries
  - QNX `dumper` `/data/var/dumper/triplex-lane.core` fault events (real x86_64 `#GP → SIGSEGV` non-canonical dereferences): **`20`** events

## 4. Security Policy & Resource Manager Authorization

- **Typed Launch & Derived Child Transition Verification:**
  - `drv-rcs` (`rcs_t`), `triplex-mgr` (`arbiter_t`), and `triplex-web` (`web_t`) launched via `on -T <type>` under QNX `secpol`; verified `secpol_type_id()` returns distinct type IDs (`rcs_t = 26`, `arbiter_t = 27`).
  - `triplex-mgr` spawns each replica via `secpol_posix_spawnattr_settypeid(NULL, &attr, "lane", 0)` (`PROCMGR_AID_SETTYPEID`), and `triplex-web` spawns `seu-ray` via `secpol_posix_spawnattr_settypeid(NULL, &attr, "fault", 0)` — verified all 5 types (`rcs_t`, `arbiter_t`, `arbiter_t__lane` / `lane_t`, `web_t`, `web_t__fault` / `fault_t`) live in `/dev/secpolgenerate/policy`.
- **Rogue Thruster Write Enforcement (`/dev/rcs/thruster`):**
  - Command: `/system/bin/seu-ray rogue`
  - Output: `ROGUE BLOCKED at write(/dev/rcs/thruster): errno=1 (Operation not permitted) [arbiter_t check enforced]`
  - Unauthorized thruster writes logged by `drv-rcs`: `1` (zero unauthorized actuation reached the orbital plant).

## 5. Raw Captured Artifacts

- [s1_nominal.json](artifacts/s1_nominal.json)
- [s2_single_fail.json](artifacts/s2_single_fail.json)
- [s3_dual_abort.json](artifacts/s3_dual_abort.json)
- [s4_storm_console.log](artifacts/s4_storm_console.log)
- [s4_triplex_storm.json](artifacts/s4_triplex_storm.json)
- [s5_hog_low.json](artifacts/s5_hog_low.json)
- [s5_hog_high.json](artifacts/s5_hog_high.json)
- [storm.kev](artifacts/storm.kev) (7.0 MB QNX 8.0 kernel trace — open in VS Code QNX System Profiler or `traceprinter -f docs/artifacts/storm.kev`)
