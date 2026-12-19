# AMR Deadlock Guard
Deterministic multi-AMR narrow-aisle traffic supervisor and deadlock resolver built in Python.

## Benchmark Results (3 AMRs, Blocked Pallet + Crossing Worker)

| Mode | Robots Completed | Deadlock Time (s) | Human Collisions | Min Human Clearance (m) |
| :--- | :---: | :---: | :---: | :---: |
| Naive Nav2 Baseline | 0/3 | 17.2 | 0 | 1.21 |
| **amr-deadlock-guard** | **3/3** | **0.0** | **0** | **1.48** |

## How It Works
* **Priority Yield-Bay Maneuver:** Lower-priority AMR-2 pulls into the passing bay (`y = +1.2 m`) during head-on conflicts and merges back cleanly after AMR-1 and AMR-3 clear.
* **Alternate-Lane Pallet Bypass:** Trailing robots dynamically detour around the blocked-aisle pallet (`x = 12.0 m`).
* **Dynamic Human Separation Ring:** Scales rover speed down smoothly as a worker crosses the aisle, maintaining a `>= 1.48 m` minimum clearance with zero collisions.

## Figures
![Deadlock Comparison](figures/fig1_deadlock_comparison.png)

## Quick Start

    python3 src/run_deadlock_benchmark.py
