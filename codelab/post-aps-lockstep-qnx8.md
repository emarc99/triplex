summary: Post-APS Real-Time Containment and 2oo3 Lockstep Self-Healing on QNX 8.0
id: post-aps-lockstep-qnx8
categories: QNX 8.0, Real-Time, Safety, Low-Level
environments: Web
status: Published
feedback link: https://github.com/qnx/codelabs
authors: Emmanuel

# Post-APS Real-Time Containment & Lockstep Self-Healing on QNX 8.0

## Why APS Is Gone in QNX 8.0 (And What Replaces It)
Duration: 0:05:00

Developers migrating from QNX SDP 7.1 to **QNX Software Development Platform (SDP) 8.0** often reach for Adaptive Partitioning (`APS`) to stop runaway threads from starving safety-critical tasks. In SDP 8.0, APS is **discontinued** so the next-generation microkernel scheduler can guarantee constant-time dispatch across multi-core SoCs.

In this 45-minute hands-on codelab, you will build a deterministic, fault-tolerant 3-replica lockstep execution pattern on **QNX 8.0** in QEMU (`x86_64`) without APS, using QNX 8.0's official real-time primitives:

1. **`SCHED_SPORADIC` + `SchedSet()`** to automatically demote a CPU-spinning replica after a 1.5 ms high-priority budget.
2. **`ClockId(pid, tid)` + `clock_gettime()`** with `PROCMGR_AID_XPROCESS_QUERY` to audit exact cross-process CPU burn.
3. **Server-driven parallel lockstep** via `name_attach()`, parked `MsgSend()`, and back-to-back `MsgReply()` wakeups across pinned cores (`ThreadCtl(_NTO_TCTL_RUNMASK, ...)`).
4. **Real physical RAM bit-flip fault injection** via `/proc/<pid>/as` (`O_RDWR` + `PROCMGR_AID_XPROCESS_DEBUG`).
5. **Live state-checkpoint scrubbing** and `tracelogger` verification in the VS Code System Profiler.

Positive
: Everything in this codelab runs inside a standard 4-vCPU QEMU `x86_64` VM built with `mkqnximage` — no physical development board required.

---

## Step 1: Boot a 4-vCPU QNX 8.0 Target with Procfs Fault Access
Duration: 0:07:00

Ensure QNX SDP 8.0 is sourced and KVM is active in WSL2 Ubuntu 24.04 (or native Linux):

```bash
# If /dev/kvm is missing on WSL2 with nestedVirtualization=true:
sudo modprobe kvm_intel
source ~/qnx800/qnxsdp-env.sh
qcc -V
```

Create a 4-vCPU QEMU image. Notice `--secure-procfs=no` for development fault-injection labs (`mkqnximage` defaults to `--secure-procfs=yes`, which strips `/proc/<pid>/as` permissions unless granted via `PROCMGR_AID_XPROCESS_DEBUG` in a security policy):

```bash
mkdir -p ~/lockstep-lab && cd ~/lockstep-lab
mkqnximage --type=qemu --arch=x86_64 --cpu=4 --secure-procfs=no --run
```

Inside the QNX target shell, verify 4 cores are online:

```sh
pidin info
```

---

## Step 2: Parallel Multi-Core Lockstep via MsgReply Fan-Out
Duration: 0:08:00

In naive client-server loops, one arbiter polls three workers sequentially over three separate RPC round-trips. In **server-driven lockstep**, each worker sends a `READY` / `RESULT` message via `MsgSend()` and stays **REPLY-blocked** on the arbiter's channel until the 100 Hz timer fires.

On each 10 ms `CLOCK_MONOTONIC` pulse:
1. The arbiter calls `MsgReply()` to all three `rcvid`s back-to-back (~3 microseconds total).
2. Because each replica is pinned to its own CPU core (`1 << (1 + lane_id)`):

```c
unsigned runmask = (1U << (1U + lane_id));
ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)runmask);
```

3. All three processes execute in true parallel and block in `MsgSend()` with their next answer.

Negative
: Pass the runmask **by value cast to `void *`** (`(void *)(uintptr_t)runmask`), not `&runmask`! Passing a pointer to an integer is a classic QNX bug that silently pins the wrong core mask.

---

## Step 3: Bounding Runaway Loops with SCHED_SPORADIC and ClockId()
Duration: 0:09:00

Suppose a cosmic-ray bit-flip corrupts a loop counter (`filter_iters` = `4` -> `0x40000004`), turning a replica into an infinite spin at priority 55. Configure `SCHED_SPORADIC` at replica startup:

```c
struct sched_param sp;
memset(&sp, 0, sizeof(sp));
sp.sched_priority               = 55;        /* Initial high priority */
sp.sched_ss_low_priority        = 12;        /* Demoted priority once budget expires */
sp.sched_ss_max_repl            = 4;         /* Max active replenishments */
sp.sched_ss_init_budget.tv_sec  = 0;
sp.sched_ss_init_budget.tv_nsec = 1500000L;  /* 1.5 ms budget */
sp.sched_ss_repl_period.tv_sec  = 0;
sp.sched_ss_repl_period.tv_nsec = 10000000L; /* 10.0 ms replenishment */
SchedSet(0, 0, SCHED_SPORADIC, &sp);
```

On the arbiter side (running on CPU 0 at `SCHED_FIFO` priority 62), arm `MsgReceive()` with an atomic kernel timeout (`5.0 ms` under nested KVM; `2.0 ms` on bare metal):

```c
struct sigevent unblock_ev;
SIGEV_UNBLOCK_INIT(&unblock_ev);
uint64_t rem_ns = 5000000ULL;
TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, &unblock_ev, &rem_ns, NULL);
int rcvid = MsgReceive(attach->chid, &rx, sizeof(rx), &rinfo);
```

When a replica spins past 1.5 ms, the QNX kernel drops it to priority 12; when the receive timeout expires, `MsgReceive()` unblocks with `ETIMEDOUT`. The arbiter then measures the exact cross-process CPU time consumed using `ClockId()`:

```c
int cid = ClockId(lane_pid, 1); /* Requires PROCMGR_AID_XPROCESS_QUERY */
struct timespec cpu_ts;
clock_gettime((clockid_t)cid, &cpu_ts);
```

Because `Triplex` retains `PROCMGR_AID_XPROCESS_QUERY` in `procmgr_ability()` while dropping all unnecessary capabilities, the audit succeeds without running every process blindly with full root abilities.

Positive
: Official QNX SDP 8.0 docs recommend standard POSIX `clock_getcpuclockid()` for portable applications. This codelab invokes the underlying QNX microkernel syscall `ClockId(pid, 1)` directly so `tracelogger` records explicit `KER_CALL :CLOCK_ID/68` audit events inside `storm.kev`.

---

## Step 4: Injecting Real RAM Bit-Flips Through /proc/\<pid\>/as
Duration: 0:08:00

Never fake fault injection with `if (fault_flag)` branches inside your flight code. Map the 64-byte controller state in an anonymous page (`mmap(..., MAP_PRIVATE | MAP_ANON, ...)`), report its virtual address `vaddr`, and mutate live process memory externally through QNX procfs:

```c
char as_path[64];
snprintf(as_path, sizeof(as_path), "/proc/%d/as", pid);
int fd = open(as_path, O_RDWR);

uint8_t byte_val = 0;
lseek(fd, (off_t)(vaddr + 0x27), SEEK_SET);
read(fd, &byte_val, 1);
byte_val ^= 0x40; /* Flip IEEE-754 double exponent MSB */
lseek(fd, (off_t)(vaddr + 0x27), SEEK_SET);
write(fd, &byte_val, 1);
close(fd);
```

Three single-bit XORs demonstrate all three radiation failure modes without modifying a line of flight guidance:
- **Offset `+0x27 ^ 0x40` (`integ_x` exponent MSB):** Silent Data Corruption (replica stays alive, replies in microseconds, and lies with maximum `+50 N` thrust).
- **Offset `+0x3B ^ 0x40` (`filter_iters` MSB):** SEFI runaway loop (`4` becomes `0x40000004` iterations).
- **Offset `+0x35 ^ 0x80` (`guard_ptr` bit 47):** Non-canonical x86_64 pointer -> instant hardware `SIGSEGV`, delivered to the arbiter as `_PULSE_CODE_DISCONNECT`.

---

## Step 5: 2oo3 Voting, ASLR-Safe CRC-32C, and Live State Scrubbing
Duration: 0:05:00

Because QNX executes PIE binaries under ASLR, pointer fields inside a process state struct (`guard_ptr`) differ across replicas. Hash **only deterministic physical state and quantized command outputs** into `CRC-32C` (`0x82F63B78`), excluding virtual pointers.

When 2 lanes match and 1 diverges, hangs, or dies:
1. The arbiter immediately outputs the 2-of-3 majority command (`0` missed cycles, `0` corrupted outputs).
2. **Avoid the QNX `REPLY`-blocked `SIGKILL` deadlock:** On QNX Neutrino, a replica that is `REPLY`-blocked inside `MsgSend()` on a server channel will NOT terminate on `kill(pid, SIGKILL)` until the server handles `_PULSE_CODE_UNBLOCK` or replies/errors the `rcvid`. Calling blocking `waitpid(pid, &st, 0)` right after `kill()` deadlocks the arbiter! Instead, call `MsgError(parked_rcvid, ECANCELED)` **before** `kill(pid, SIGKILL)`, handle `_PULSE_CODE_UNBLOCK` with `MsgError(pulse.value.sival_int, EINTR)` in `MsgReceive()`, and reap exited replicas non-blockingly via `waitpid(-1, &st, WNOHANG)`.
3. Spawn a clean binary via `posix_spawn()` using `secpol_posix_spawnattr_settypeid(NULL, &attr, "lane", 0)` (transitioning the child from `arbiter_t` to `lane_t` / `arbiter_t__lane` per `derive_type arbiter_t lane lane_t;`), reject any late message from stale PIDs (`irx.lane.pid != g_lanes[lid].pid`), and attach the latest 56-byte unanimous checkpoint (`g_last_good_scrub`) to the replacement's first `MsgReply()` (`has_scrub = 1`).
4. The replacement restores its local `guard_ptr` and rejoins `3oo3` lockstep on the next 10 ms cycle.

---

## Step 6: Capturing and Reading the Kernel Trace (.kev)
Duration: 0:03:00

Verify lockstep wakeups, `SCHED_SPORADIC` priority drops, and `_PULSE_CODE_DISCONNECT` events directly in the instrumented kernel:

```sh
tracelogger -s 6 -f /data/triplex/storm.kev &
/system/bin/seu-ray storm 24 180
wait
```

Copy `/data/triplex/storm.kev` back to your host (`scp -P 2222 root@127.0.0.1:/data/triplex/storm.kev .`) and open it in **VS Code QNX Toolkit -> System Profiler** (or run `traceprinter -f storm.kev`) to inspect:
- Simultaneous `MSG_REPLY` unblocks across CPUs 1, 2, and 3 every 10 ms (verified on QNX 8.0: `triplex-mgr` 5,361 runs on CPU 0; `triplex-lane` distributed across CPUs 1, 2, 3).
- `SCHED_SET` (`SCHED_SPORADIC` prio `55 -> 12`) budget enforcement and `CLOCK_ID` (`ClockId(pid, 1)`) CPU audits during `sefi` injections.
- `PROCCREATE_NAME` respawn cycles (`1.62–5.43 ms` heal latency, `0` missed 100 Hz cycles across all 24 storm hits — see `docs/QNX_TARGET_RESULTS.md`).

![QNX SDP 8.0 4-Core Kernel Trace Timeline](../docs/kernel_trace_storm.svg)

---

## Where Triplex Takes This Pattern
Duration: 0:02:00

![Triplex Live QNX SDP 8.0 Mission Control HUD](../docs/mission_control_qnx8.png)

The complete **Triplex** reference project extends this codelab pattern into a 2D Clohessy-Wiltshire orbital docking flight computer with:
- A zero-trust `/dev/rcs/thruster` resource manager enforcing `secpol_resmgr_attach()` + `ConnectClientInfoExt(..., _NTO_CLIENTINFO_GETGROUPS | _NTO_CLIENTINFO_GETTYPEID)` so compromised lanes cannot bypass the voter.
- Side-by-side comparison proving why `1-Lane` and `1oo2 Dual` both fail under a single RAM exponent flip while `3oo3 Triplex` soft-docks through a 24-hit radiation storm (`x = 0.0998 m`, `vx = -0.0448 m/s`, identical to nominal).
- Real-time terminal HUD (`triplex-tui`) and HTML5 Canvas Mission Control dashboard (`triplex-web`).
