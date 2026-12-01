# Results

These come from PX4 SITL + Gazebo runs (`docs/LOCAL_RUN.md`, steps 4-5) on
30 November 2026.

**Setup:**

| Item | Value |
|---|---|
| PX4 | v1.16.2 (`release/1.16`), `gz_x500` |
| Gazebo | Harmonic 8.15 |
| ROS 2 | Humble |
| `px4_msgs` | `release/1.16` |
| Micro XRCE-DDS Agent | v2.4.2 |
| OS | Ubuntu 22.04 on WSL2 with WSLg |
| PX4 parameters | `NAV_DLL_ACT 0`, `COM_RCL_EXCEPT 4`, `COM_OF_LOSS_T 3` |
| Scenario | Default UGV scenario |

The submitted main run is **run E**, the first run with the final code.

| File | Content |
|---|---|
| `tracker_log.csv` | Main run E: the tracker's 10 Hz log (time, state, horizontal UAV-UGV distance, positions, UGV freshness) |
| `evaluation.txt` | `evaluate_log` output for that CSV |
| `run_logs/` | Main run E: launch output with the state transitions, and the PX4 console |
| `run_f/` | Second run with the final code: CSV, scorer, launch, PX4 console |
| `history/` | Revision 6 runs: main, repeat, the aborted first attempt, the recorded run A; and `BEFORE_AFTER.md` |
| `test_logs/` | Offline tests and the colcon build log |
| `record_mission.sh` | One-command run used for recording |
| `../docs/recording.mp4` | Screen recording of main run E (≤ 2 min) |

The 27 MB PX4 flight logs, rosbags and raw capture frames are kept outside
the repository.

## Main run E: timeline (seconds from node start)

| t | State |
|---|---|
| 0.0 | SEARCH |
| 0.4 | TAKEOFF (OFFBOARD + ARM) |
| 12.7 | TRACK |
| 32.7 → 33.8 | HOLD → TRACK (dropout 1) |
| 44.7 → 45.3 | HOLD → TRACK (dropout 2) |
| 56.4 | ASSIST |
| 64.0 | LAND |
| 70.2 | DONE (landed, disarmed) |

## Main run E: scorer output (`evaluation.txt`)

```
rows: 817 (TRACK rows with distance: 420)
tracking error during TRACK: mean 0.89 m, max 2.77 m
acquisition time: 13.30 s
dropout recoveries: ['0.00 s', '0.00 s'], unrecovered: 0
final state: DONE, final distance: 1.42 m
OVERALL: PASS (project scorer, not the official harness) - 6/6 checks
```

- **Within 2 m:** 394 of 420 TRACK ticks.
- **Peaks:** they follow each dropout, because HOLD keeps a fixed point
  while the UGV keeps moving (a known limitation).
- **Mean TRACK altitude:** 4.97 m.
- **Touchdown:** 1.32 m from the UGV's noise-free route-model position.
- **Final distance:** the scorer takes the last logged row, which is
  measured to the tracker's estimate and moves with the pose noise after
  landing.

## All runs (same scenario, fresh PX4 + Gazebo each time)

| Run | Code | Mean / max TRACK | ≤ 2 m | Acquisition | Recoveries | Final | Result |
|---|---|---|---|---|---|---|---|
| E, main | final | 0.89 / 2.77 m | 93.8% | 13.3 s | 0.0, 0.0 s | 1.42 m | PASS 6/6 |
| F | final | 0.84 / 2.76 m | 94.7% | 11.8 s | 0.0, 0.0 s | 1.35 m | PASS 6/6 |
| Rev 6 main | rev 6 | 0.90 / 2.78 m | 94.3% | 7.2 s | 0.0, 0.1 s | 1.23 m | PASS 6/6 |
| Rev 6 repeat | rev 6 | 1.02 / 2.79 m | 94.3% | 13.3 s | 0.0, 0.0 s | 1.29 m | PASS 6/6 |
| Rev 6 A (recorded) | rev 6 | 0.97 / 2.77 m | 93.5% | 13.4 s | 0.0, 0.1 s | 1.06 m | PASS 6/6 |
| Rev 6 B | rev 6 | 0.90 / 2.92 m | 94.6% | 9.6 s | 0.2, 0.0 s | 1.17 m | PASS 6/6 |
| Rev 6 C | rev 6 | 0.91 / 2.79 m | 94.6% | 10.9 s | 0.1, 0.0 s | 1.05 m | PASS 6/6 |
| Rev 6 D | rev 6 | 0.99 / 3.92 m | 92.1% | 10.2 s | 1.02, 0.0 s | 1.09 m | PASS 6/6 |

Logs for Rev 6 runs B, C and D are kept outside the repository.

## The fix after integration (defect 5)

- **Paused FSM ticks:** 45-46% before the fix, 0% after (arrival-time
  replay of the rosbags). Under the old rule, the same arrivals in runs E
  and F would have paused 44-46%.
- **Worst recovery:** ≤ 1.02 s before, 0.00 s after.
- **Unchanged or better:** mean, max, ≤ 2 m share, landing and disarming.
- **Watch item:** touchdown is 1.32-1.33 m against 1.17-1.27 m before.
  - The tracker's LAND handover point is unchanged: 0.86-0.89 m, against
    0.80-1.24 m before.
  - So the difference arises in PX4's descent.
  - With two runs this is not established as an effect of the fix.

Full table: `history/BEFORE_AFTER.md`.

## First attempt (revision 6, aborted)

- **What happened:** with PX4's default `COM_OF_LOSS_T` (1 s), the first
  run reached TRACK and then ended `ABORTED: offboard lost`.
- **Evidence:** the PX4 log shows `offboard_control_signal_lost`, "time
  jump detected" warnings, and a 2 m position jump in one 0.1 s tick.
- **Cause:** the Gazebo clock stalled under WSL2. Defect 5 was a likely
  contributor.
- **Fix:** `COM_OF_LOSS_T 3` for simulation. See `docs/debugging.md`,
  defects 4 and 5.
