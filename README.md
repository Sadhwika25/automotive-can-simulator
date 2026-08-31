# Automotive CAN Bus Network & ECU Telemetry Simulator

![Python](https://img.shields.io/badge/Python-3.8%2B-blue.svg)
![Protocol](https://img.shields.io/badge/Protocol-CAN%202.0A%20%2F%20ISO%2011898-orange.svg)
![Domain](https://img.shields.io/badge/Domain-Automotive%20Electronics%20%7C%20HIL%20Testing-green.svg)
![License](https://img.shields.io/badge/License-MIT-brightgreen.svg)

A multi-threaded automotive **Controller Area Network (CAN 2.0A)** simulator modeling inter-ECU communication across a shared 2-wire differential broadcast bus. Includes periodic message encoding/decoding, priority arbitration, real-time telemetry sniffing, and automated ADAS emergency braking triggers.

---

## 📌 Key Architectural Features

- **Multi-Node Concurrent Architecture:** Simulates independent Electronic Control Units (ECUs) running as concurrent real-time threads.
- **Binary Payload Serialization:** Encodes and unpacks binary payloads using Big-Endian network byte formatting (`struct` serialization) matching industry DBC specifications.
- **Priority Bitwise Arbitration:** Respects CAN identifier priority (e.g., Emergency Brake `0x050` > Wheel Speed `0x100` > Radar `0x200`).
- **Reactive ADAS Safety Logic:** Brake Control Module (EBCM) continuously decodes speed and obstacle telemetry, actuating 120-bar hydraulic emergency braking upon critical closing thresholds ($d < 12\text{ m}$).
- **Diagnostic Telemetry Sniffer:** Real-time stream monitor displaying timestamps, CAN IDs, decoded vehicle telemetry, and bus load metrics.

---

## 🚗 Simulated ECU Network

```
  ┌────────────────────────┐         ┌────────────────────────┐
  │   Wheel Speed Module   │         │    ADAS Radar Module   │
  │    (CAN ID: 0x100)     │         │    (CAN ID: 0x200)     │
  │  Speed, RPM, Gear (50ms)│         │ Distance, Rel Spd(100ms│
  └───────────┬────────────┘         └───────────┬────────────┘
              │                                  │
  ════════════╪══════════════════════════════════╪═════════════════  ◄── CAN BUS (CAN_H / CAN_L)
              │                                  │
  ┌───────────┴────────────┐         ┌───────────┴────────────┐
  │  Brake Control (EBCM)  │         │ Diagnostic Bus Sniffer │
  │    (CAN ID: 0x300)     │         │    (CAN ID: 0x7DF)     │
  │ Emergency Frame: 0x050 │         │ Telemetry & Bus Health │
  └────────────────────────┘         └────────────────────────┘
```

---

## 📊 Frame Mapping (DBC Specification)

| CAN ID | Node Name | Period | Payload Mapping (8 Bytes) | Description |
| :---: | :---: | :---: | :---: | :---: |
| `0x050` | `BRAKE_ACTUATOR` | Event-Driven | `[Mode: 1B][Status: 1B][Pressure: 2B][Tag: 4B]` | High-priority emergency braking command ($120\text{ Bar}$) |
| `0x100` | `WHEEL_SPEED_ECU` | $50\text{ ms}$ ($20\text{ Hz}$) | `[Speed: 2B][RPM: 2B][Gear: 1B][Brake: 1B][CRC: 2B]` | Vehicle longitudinal velocity ($0.01\text{ km/h/bit}$) and engine speed |
| `0x200` | `ADAS_RADAR_ECU` | $100\text{ ms}$ ($10\text{ Hz}$) | `[Dist: 2B][RelSpeed: 2B][Type: 1B][Conf: 1B][Cnt: 2B]` | Forward obstacle distance ($0.1\text{ m/bit}$) & closing velocity |

---

## 🚀 How to Run

1. Clone the repository:
   ```bash
   git clone https://github.com/<YOUR_GITHUB_USERNAME>/automotive-can-simulator.git
   cd automotive-can-simulator
   ```

2. Run the simulation directly (uses standard Python library, no extra drivers required):
   ```bash
   python can_network_simulator.py
   ```

---

## 💻 Sample Output

```text
=====================================================================================
 [CAN BUS SNIFFER ACTIVE] - Real-Time Automotive Telemetry Stream
=====================================================================================
TIME     | CAN ID   | NODE NAME            | DLC  | DECODED TELEMETRY & PAYLOAD
-------------------------------------------------------------------------------------
  0.05s  | 0x100    | WHEEL_SPEED_ECU      | 8    | Speed:  65.1 km/h | Engine RPM: 2278 | Gear: 4
  0.10s  | 0x100    | WHEEL_SPEED_ECU      | 8    | Speed:  65.0 km/h | Engine RPM: 2265 | Gear: 4
  0.10s  | 0x200    | ADAS_RADAR_ECU       | 8    | Obstacle Dist:  44.8 m | Rel Speed: -2.5 m/s | Conf: 98%
  ...
  3.20s  | 0x200    | ADAS_RADAR_ECU       | 8    | Obstacle Dist:  11.8 m | Rel Speed: -2.5 m/s | Conf: 98%
  3.20s  | 0x050    | BRAKE_ACTUATOR       | 8    | 🚨 *** EMERGENCY BRAKE ACTUATED (120 BAR) - COLLISION IMMINENT ***
=====================================================================================
```

---

## 📄 License
This project is licensed under the [MIT License](LICENSE).
