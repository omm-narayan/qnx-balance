# qnx-balance

A 1 kHz hard real-time balance controller for a simulated wheeled inverted pendulum, plus a wake-up jitter benchmark.
One portable POSIX C file builds for **QNX 8.0** (`qcc`) and **Linux** (`gcc`), so the same control loop can be timed on both.

QNX Global Hackathon entry. Category: **Robotics & Medical**.

## What it does
- Simulated plant: linearised wheeled inverted pendulum, integrated with 10 sub-steps per control cycle.
- Controller: PID on pitch angle, run in a fixed 1 ms loop with absolute-time sleeps (`clock_nanosleep`, `TIMER_ABSTIME`), `SCHED_FIFO` priority 50.
- Every cycle logs the wake-up latency (actual wake time minus ideal wake time) and the pitch angle to a CSV.
- Prints mean / p50 / p99 / p99.9 / max jitter and whether the pendulum stayed balanced.

## Build and run
QNX 8.0 SDP 8.0.0, target x86_64 (QEMU VM, KVM):
```
source ~/qnx800/qnxsdp-env.sh
qcc -Vgcc_ntox86_64 -O2 -o balance_qnx src/balance.c -lm        # aarch64: -Vgcc_ntoaarch64le
scp balance_qnx qnxuser@<qnx-host>:/tmp/ && ssh qnxuser@<qnx-host> "/tmp/balance_qnx 10 /tmp/qnx.csv 1"
```
Linux (tested on Jetson Orin Nano, aarch64):
```
gcc -O2 -o balance_linux src/balance.c -lm
sudo ./balance_linux 10 results/linux.csv 1      # args: seconds, csv path, 1 = request SCHED_FIFO
python3 scripts/stats.py
```

## Results (10 s, 10 000 cycles at 1 kHz; jitter in microseconds)
| run | mean | p50 | p99 | p99.9 | max | spread (p99.9 - p50) |
|---|---|---|---|---|---|---|
| Linux, Jetson Orin Nano (aarch64, bare metal, no root so no SCHED_FIFO) | 3.3 | 2.9 | 11.3 | 17.7 | 25.5 | 14.8 |
| Linux, x86_64 workstation | 54.6 | 54.3 | 61.1 | 86.8 | 93.6 | 32.5 |
| QNX 8.0 x86_64, QEMU/KVM VM (qnxuser) | 836.2 | 833.5 | 871.2 | 916.4 | 994.4 | 83.0 |
| QNX 8.0 x86_64, QEMU/KVM VM (sudo) | 167.9 | 166.6 | 190.1 | 242.9 | 257.8 | 76.3 |

In all four runs the pendulum stayed balanced (final pitch -0.00019 rad).

## Honest caveats
- The QNX numbers come from a **virtual machine**. QEMU adds its own timer jitter, so they are not a fair comparison with bare-metal Linux and should not be read as QNX being slower.
- On QNX the large, steady offset is the default 1 ms system tick: `ClockPeriod()` was refused even with sudo in this VM, so wake-ups land on tick boundaries. The offset varies per run with where the loop starts relative to the tick.
- QNX has no BSP for the Jetson Orin Nano and ships only an x86_64 QEMU image, so QNX on Jetson hardware was not possible; the Jetson run is the Linux baseline.
- Planned next step: run on QNX 8.0 on a Raspberry Pi 5 (officially supported) for a bare-metal comparison, and add CPU load to compare worst-case jitter.

## Files
- `src/balance.c`: controller, plant, benchmark
- `scripts/stats.py`: jitter statistics from the CSVs
- `results/`: raw per-cycle CSVs (cycle, jitter_ns, theta)

Licence: MIT.
