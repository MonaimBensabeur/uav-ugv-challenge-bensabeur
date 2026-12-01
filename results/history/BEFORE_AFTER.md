# Before / after the PX4-status freshness fix (defect 5)

"Paused ticks" replays the recorded rosbag arrival times of `vehicle_status_v1` and `vehicle_land_detected` through each code version's freshness rule at the 10 Hz tick times (rev 6: 0.5 s / 0.5 s; final: 1.5 s / 2.5 s). The tracker does not log this flag. Main and repeat had no rosbag. Other columns come from each run's CSV and `evaluate_log`. Produced by `compare_before_after.py` (presentation evidence tools).

| Run | Code | Paused ticks (replay) | Longest pause | Mean TRACK | Max TRACK | TRACK ≤ 2 m | Recoveries | Acquisition | Final dist. | DONE + disarmed | Scorer |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Main | rev 6 (0.5/0.5 s) | — | — | 0.90 m | 2.78 m | 94.3% | 0.00, 0.10 s | 7.2 s | 1.23 m | yes | PASS 6/6 |
| Repeat | rev 6 (0.5/0.5 s) | — | — | 1.02 m | 2.79 m | 94.3% | 0.00, 0.00 s | 13.3 s | 1.29 m | yes | PASS 6/6 |
| Capture A | rev 6 (0.5/0.5 s) | 46% | 0.6 s | 0.97 m | 2.77 m | 93.5% | 0.00, 0.10 s | 13.4 s | 1.06 m | yes | PASS 6/6 |
| Capture B | rev 6 (0.5/0.5 s) | 45% | 0.7 s | 0.90 m | 2.92 m | 94.6% | 0.20, 0.00 s | 9.6 s | 1.17 m | yes | PASS 6/6 |
| Capture C | rev 6 (0.5/0.5 s) | 46% | 0.6 s | 0.91 m | 2.79 m | 94.6% | 0.10, 0.00 s | 10.9 s | 1.05 m | yes | PASS 6/6 |
| Capture D | rev 6 (0.5/0.5 s) | 46% | 1.0 s | 0.99 m | 3.92 m | 92.1% | 1.02, 0.00 s | 10.2 s | 1.09 m | yes | PASS 6/6 |
| Run E | patched (1.5/2.5 s) | 0% | 0.0 s | 0.89 m | 2.77 m | 93.8% | 0.00, 0.00 s | 13.3 s | 1.42 m | yes | PASS 6/6 |
| Run F | patched (1.5/2.5 s) | 0% | 0.0 s | 0.84 m | 2.76 m | 94.7% | 0.00, 0.00 s | 11.8 s | 1.35 m | yes | PASS 6/6 |

**BEFORE** (6 runs): paused 46% (replay, 4 bagged runs); mean TRACK 0.90–1.02 m; max 2.77–3.92 m; within 2 m 92.1–94.6%; worst recovery 1.02 s; acquisition 7.2–13.4 s; final 1.05–1.29 m; DONE 6/6; PASS 6/6  
**AFTER** (2 runs): paused 0% (replay, 2 bagged runs); mean TRACK 0.84–0.89 m; max 2.76–2.77 m; within 2 m 93.8–94.7%; worst recovery 0.00 s; acquisition 11.8–13.3 s; final 1.35–1.42 m; DONE 2/2; PASS 2/2  
Control (Run E): with the OLD 0.5 s windows these same arrivals would have paused 46% of ticks (longest 0.8 s).  
Control (Run F): with the OLD 0.5 s windows these same arrivals would have paused 44% of ticks (longest 0.6 s).  
