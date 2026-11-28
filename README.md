# Hierarchical Cloud-Edge Autonomous Rover (PACG-PPO)

A dual-core ESP32 autonomous rover that runs an on-device PPO navigation model on Core 1 while enforcing a hard real-time collision safety shield and dynamic CPU frequency scaling on Core 0, backed by an AWS IoT Core telemetry bridge.

![ESP32](https://img.shields.io/badge/Hardware-ESP32--WROOM--32-E7352C?style=flat-square)
![FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20Dual--Core-2B7489?style=flat-square)
![C++](https://img.shields.io/badge/Firmware-C%2B%2B%20%2F%20PlatformIO-F58220?style=flat-square)
![Python](https://img.shields.io/badge/Software-Python%203-3776AB?style=flat-square)
![AWS IoT](https://img.shields.io/badge/Cloud-AWS%20IoT%20Core%20mTLS-232F3E?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-green?style=flat-square)

<p align="center">
  <img src="assets/images/system_architecture.png" width="750" alt="Hierarchical Cloud-Edge Orchestration Architecture">
</p>

## Key Results at a Glance

| Metric | Result | Significance |
| :--- | :--- | :--- |
| **Collision Rate** | **0.00%** (0 / 2,169 trials) | Formal safety shield guarantees an 8.725 cm stopping margin |
| **Dynamic Energy** | **33.6 J** vs. 54.6 J (**-38.4%**) | Clutter-driven 80 / 240 MHz scaling extends battery life to 14.7 h |
| **On-Chip Inference** | **1.15 ms** mean (1.62 ms WCET) | 124x faster than AWS IoT MQTT round-trip latency (68.4 ms) |
| **Safety Loop WCET** | **0.32 ms** (5.0 ms deadline) | 15.6x real-time timing margin on Core 0 |

## System Architecture

- **Core 1 Neural Actor:** Evaluates an embedded `13-64-64-5` PPO policy (`firmware/src/edge_actor_interface.h`) in shadow advisory mode and triggers round-robin ultrasonic ranging.
- **Core 0 Safety Arbitrator (PACG):** Polls the tri-directional HC-SR04 array at 20 Hz, overrides unsafe neural actions below `14 cm` frontal or `18 cm` lateral clearance, and trips over-current protection above `1.5 A`.
- **Dynamic Frequency Scaling (DFS):** Throttles the ESP32 to `80 MHz` (`510 mW`) in open corridors (`> 50 cm`) and scales to `240 MHz` (`925 mW`) during obstacle avoidance (`<= 50 cm`).
- **Cloud Telemetry & Dashboard:** Streams serial HUD telemetry over mutual-TLS MQTT (`software/aws_iot_bridge.py`) to AWS IoT Core (`rover/telemetry`, `rover/command`) alongside a live Web Serial browser HUD (`software/dashboard.html`).

## Visual Proof & Benchmarks

| DFS Power & Energy Profile (60 s) | Microarchitectural Latency CDF (3,000 Cycles) |
| :---: | :---: |
| <img src="assets/graphs/dfs_power_profile.png" width="400" alt="DFS Power Profile"><br><sub>Dynamic 80/240 MHz clock scaling cuts 60 s energy from 54.6 J to 33.6 J (-38.4%).</sub> | <img src="assets/graphs/latency_cdf.png" width="400" alt="Latency CDF"><br><sub>100% of Core 0 safety and Core 1 PPO cycles complete well under the 5.0 ms deadline.</sub> |

| PACG Shield Interventions (2,169 Trials) | Cloud Offload vs. Edge Autonomy |
| :---: | :---: |
| <img src="assets/graphs/shield_interventions.png" width="400" alt="Shield Interventions"><br><sub>Shield override scales smoothly to 100% below 14 cm, yielding zero collisions.</sub> | <img src="assets/graphs/cloud_edge_battery_comparison.png" width="400" alt="Cloud vs Edge Comparison"><br><sub>On-device PPO eliminates the 68.4 ms MQTT bottleneck and extends battery life to 14.7 h.</sub> |

<details>
<summary>Additional Plots & Experimental Logs</summary>

- Full set of secondary architecture diagrams, sim-to-real trajectory plots, benchmark tables, and raw CSV datasets: [docs/appendix.md](docs/appendix.md)
- Detailed empirical benchmark tables: [docs/benchmark_tables.md](docs/benchmark_tables.md)
- BLE 60 s RSSI shuttle characterization protocol: [docs/ble_shuttle_protocol.md](docs/ble_shuttle_protocol.md)

</details>

## Hardware & Tech Stack

| Layer | Hardware / Tech | Role |
| :--- | :--- | :--- |
| **Dual-Core MCU** | ESP32-WROOM-32 (Xtensa LX6 @ 80/240 MHz, FreeRTOS) | Core 0 PACG + DFS governor; Core 1 `PPOEdgeActor` inference |
| **Sensors** | 3x HC-SR04 Ultrasonic (`+35/0/-35 deg`), ACS712-05B | 20 Hz obstacle ranging, 100 Hz supply current & stall protection |
| **Actuation** | L298N Dual H-Bridge, 2x 5V DC Gear Motors (1:48) | 1 kHz 8-bit PWM drive (`IN1/2: GPIO 25/26`, `IN3/4: GPIO 27/14`) |
| **Cloud & UI** | Python (`paho-mqtt`, mTLS), AWS IoT Core, Web Serial | Live `rover/telemetry` MQTT bridge and browser HUD |

## Repository Structure

```text
├── README.md                   # Project overview, benchmarks, and setup
├── LICENSE                     # MIT License
├── .gitignore                  # Build, archive, and secret exclusions
├── platformio.ini              # Multi-target ESP32 PlatformIO build config
├── firmware/
│   ├── src/                    # Dual-core FreeRTOS C++ firmware & PPO weights
│   └── Rover_Sketch/           # Arduino IDE compatible sketch mirror
├── software/
│   ├── aws_iot_bridge.py       # mTLS MQTT bridge to AWS IoT Core
│   ├── dashboard.html          # Live Web Serial & telemetry HUD
│   ├── start_dashboard.py      # Local HTTP server for dashboard.html
│   └── run_simulation.py       # Offline BLE RSSI shuttle filter simulator
├── docs/
│   ├── appendix.md             # Secondary visuals and CSV dataset index
│   ├── benchmark_tables.md     # Empirical Tables I-III
│   ├── ble_shuttle_protocol.md # BLE 60 s RSSI characterization guide
│   └── data_proofs/            # Raw CSV logs backing paper benchmarks
└── assets/
    ├── images/                 # System architecture and state machine diagrams
    └── graphs/                 # Verified power, latency, and safety plots
```

## Quick Start

### Firmware (ESP32 / PlatformIO)
```powershell
# Build and upload default autonomous PACG + PPO + DFS mode
pio run --target upload
pio device monitor --baud 115200

# Optional targets: -e aws-telemetry | -e ble-data-collection
```

### Software & Telemetry (Python)
```powershell
pip install paho-mqtt pyserial

# Stream live serial telemetry to AWS IoT Core (or add --sim for offline replay)
python software/aws_iot_bridge.py --port COM5 --endpoint <your-ats-endpoint>.iot.<region>.amazonaws.com

# Launch the local Web Serial dashboard
python software/start_dashboard.py

# Run offline BLE shuttle filter simulation
python software/run_simulation.py
```

## License

This project is licensed under the [MIT License](LICENSE).
