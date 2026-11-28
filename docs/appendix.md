# Appendix: Additional Diagrams, Benchmark Tables & Empirical Logs

## Additional Architecture & Validation Visuals

| Three-Tier Cloud-Edge Diagram | Dual-Core FreeRTOS Timing Pipeline |
| :---: | :---: |
| <img src="../assets/images/three_tier_architecture.png" width="400" alt="Three-Tier Architecture"><br><sub>Three-tier deployment across AWS cloud training, ESP32 dual-core edge, and rover hardware.</sub> | <img src="../assets/images/dual_core_timing_pipeline.png" width="400" alt="Dual-Core Timing Pipeline"><br><sub>FreeRTOS Core 0 / Core 1 task execution timeline within the 5.0 ms real-time budget.</sub> |

| PACG Safety Shield State Machine | Sim-to-Real Trajectory Validation |
| :---: | :---: |
| <img src="../assets/images/pacg_state_machine.png" width="400" alt="PACG State Machine"><br><sub>Deterministic state transitions across clear, lateral wall, caution, and emergency stop regimes.</sub> | <img src="../assets/graphs/sim_to_real_trajectory.png" width="400" alt="Sim-to-Real Trajectory"><br><sub>Comparison of simulated PPO path vs. physical rover trajectory around obstacles.</sub> |

## Detailed Documentation & Raw Datasets

- **Empirical Benchmark Tables:** [benchmark_tables.md](benchmark_tables.md)
- **BLE 60 s Shuttle Protocol & CSV Schema:** [ble_shuttle_protocol.md](ble_shuttle_protocol.md)
- **Raw CSV Proof Datasets:** [data_proofs/](data_proofs/)
  - `figure1_power_profile_timeseries_points.csv` — 60 s DFS power & current trace
  - `figure2_latency_cdf_data_points.csv` — 3,000 FreeRTOS cycle latency measurements
  - `figure3_shield_interventions_data_points.csv` — 2,169 hardware safety shield trials
  - `figure4_trajectory_waypoints_proof.csv` & `figure4_obstacle_ground_truth.csv` — Sim-to-real waypoint logs
  - `figure5a_cloud_edge_latency_points.csv` & `figure5b_battery_autonomy_points.csv` — Cloud vs. edge benchmark data
