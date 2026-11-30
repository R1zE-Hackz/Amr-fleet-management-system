<div align="center">

# 🏥 Hospital AMR Fleet Automation & Control System

**A Full-Stack Multi-Robot Hospital Logistics Simulation Integrating Webots, OpenPLC & a Live Web HMI**

<p>
  <img src="https://img.shields.io/badge/Robots-3%20Dynamic%20AMRs-00B4D8?style=for-the-badge&logo=robotframework&logoColor=white" alt="3 AMRs" />
  <img src="https://img.shields.io/badge/Simulation-Webots-FF6B35?style=for-the-badge" alt="Webots" />
  <img src="https://img.shields.io/badge/PLC-OpenPLC%20v66.2-2ECC71?style=for-the-badge" alt="OpenPLC" />
  <img src="https://img.shields.io/badge/Python-3.13-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python 3.13" />
  <img src="https://img.shields.io/badge/HMI%20Backend-Node.js-339933?style=for-the-badge&logo=nodedotjs&logoColor=white" alt="Node.js" />
  <img src="https://img.shields.io/badge/Frontend-HTML5%20%7C%20CSS3%20%7C%20JS-F7DF1E?style=for-the-badge&logo=javascript&logoColor=black" alt="Frontend" />
</p>

<p>
  <a href="#-system-architecture">Architecture</a> •
  <a href="#-key-features">Features</a> •
  <a href="#-repository-structure">Project Structure</a> •
  <a href="#-quick-start">Quick Start</a> •
  <a href="#-testing--verification">Testing</a> •
  <a href="#-contributors">Team</a>
</p>

<!-- TODO: Replace with a GIF or screenshot showing Webots + Live HMI side-by-side -->
<!-- ![Hospital AMR Demo](assets/demo.gif) -->

</div>

---

## 🌟 Overview

The **Hospital AMR Fleet Automation System** simulates an end-to-end autonomous hospital delivery network where **three Autonomous Mobile Robots (`AMR_1`, `AMR_2`, `AMR_3`)** navigate a shared clinical floorplan, execute dispatched transport jobs, avoid traffic deadlocks, monitor battery telemetry, and autonomously return to base when needed.

Unlike pure software-only pathfinding demos, this project bridges **industrial automation (OpenPLC)**, **3D robotics physics (Webots)**, and a **real-time operator dashboard (Web HMI)** through a modular JSON runtime bridge and Node.js server.

---

## 🏗️ System Architecture

```text
┌─────────────────────────────────────────────────────────────────────────┐
│                    🖥️  LIVE WEB HMI (V62_RETURN_LIVE)                   │
│         index.html • styles.css • ui.js • PlcClient.js / MockClient.js  │
└───────────────────────────────────┬─────────────────────────────────────┘
                                    │ HTTP / Live Telemetry & Commands
                                    ▼
┌─────────────────────────────────────────────────────────────────────────┐
│                      ⚙️  NODE.JS BRIDGE (server.js)                     │
│            Bridges HMI Operator Actions ↔ OpenPLC ↔ Runtime IPC         │
└──────────────────┬───────────────────────────────────┬──────────────────┘
                   │ PLC Logic (PLCopen XML)           │ JSON State/Cmd IPC
                   ▼                                   ▼
┌────────────────────────────────────┐  ┌─────────────────────────────────┐
│    🏭 OpenPLC Controller (V66.2)   │  │     📂 runtime/ IPC Layer       │
│  OpenPLC_Hospital_AMR_PLC_V66_2    │  │  • commands/ (AMR_1..3, session)│
│  Industrial Safety & Dispatch Logic│  │  • states/   (live telemetry)   │
└────────────────────────────────────┘  │  • job_requests/ & traffic/     │
                                        │  • estop.json (Global E-Stop)   │
                                        └────────────────┬────────────────┘
                                                         │
                                                         ▼
┌─────────────────────────────────────────────────────────────────────────┐
│              🤖 WEBOTS 3-AMR SIMULATION (hospital_world_v25.wbt)        │
│                                                                         │
│   🧠 Supervisory Fleet Brain:  controllers/plc_brain/plc_brain.py       │
│   🚗 Robot Controllers (x3):   controllers/amr_controller/              │
│      ├── amr_controller.py      (Core robot state machine & execution)  │
│      ├── navigation_planner.py  (Dynamic routing & obstacle/traffic)    │
│      └── return_planner.py      (Autonomous return-to-dock / charging)  │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## ✨ Key Features

| Module | Capability | Core Files |
| :--- | :--- | :--- |
| 🚗 **3-AMR Dynamic Fleet** | Stress-tested concurrent operation of `AMR_1`, `AMR_2`, and `AMR_3` in a shared hospital floorplan. | `amr_controller.py`, `hospital_world_v25.wbt` |
| 🧭 **Modular Path & Return Planning** | Dedicated navigation planner for active deliveries paired with a specialized return planner for docking/return workflows. | `navigation_planner.py`, `return_planner.py` |
| 🏭 **Industrial PLC Integration** | Full OpenPLC logic (`V66.2`) paired with a Webots supervisory `plc_brain` for industrial-style dispatch and interlocks. | `OpenPLC_Hospital_AMR_PLC_V66_2_FULL.xml`, `plc_brain.py` |
| 🔋 **Live Battery & Return Telemetry** | Real-time state reporting (`V62`) streaming robot pose, status, return state, and battery metrics to the HMI. | `runtime/states/AMR_*.json`, `V62_RETURN_BATTERY_TELEMETRY_README.txt` |
| 🚦 **Traffic & Job Queue Management** | Structured runtime queues for incoming hospital delivery jobs and multi-robot corridor traffic arbitration. | `runtime/job_requests/`, `runtime/traffic/` |
| 🛑 **Global Emergency Stop (E-Stop)** | Instantaneous fleet-wide halt mechanism propagated across the HMI, bridge, and Webots controllers. | `runtime/estop.json` |
| 🖥️ **Live & Mock HMI Modes** | Responsive web dashboard supporting both live PLC/Webots telemetry (`PlcClient.js`) and standalone UI testing (`MockClient.js`). | `Hospital_AMR_HMI_V62_RETURN_LIVE/` |
| 🧪 **Automated Logic Regression Tests** | Standalone unit and regression tests validating planner routing and controller state transitions outside Webots. | `controller_logic_test.py`, `planner_test.py` |

---

## 🛠️ Tech Stack

| Layer | Technologies |
| :--- | :--- |
| **3D Robotics Simulator** | Webots (`hospital_world_v25.wbt`) |
| **Robot & Fleet Controllers** | Python 3.13 |
| **Industrial Control (PLC)** | OpenPLC Editor / Runtime (PLCopen XML `V66.2`) |
| **HMI Backend & Bridge** | Node.js (`server.js`), File-based JSON Runtime IPC |
| **HMI Frontend** | HTML5, CSS3, Modular Vanilla JavaScript (`PlcClient.js`, `MockClient.js`) |
| **Launch Automation** | Windows Batch Script (`START_WEBOTS.bat`) |

---

## 📂 Repository Structure

```text
Hospital_AMR/
├── OpenPLC_Hospital_AMR_PLC_V66_2_FULL.xml         # Full OpenPLC logic (V66.2)
├── README_FINAL.txt                                # Final project handoff notes
│
├── Hospital_AMR_HMI_V62_RETURN_LIVE/               # Live Web HMI & Node.js Bridge
│   ├── index.html                                  # Operator dashboard layout
│   ├── server.js                                   # Node.js HTTP/bridge server
│   ├── START_WEBOTS.bat                            # One-click Webots launcher (Windows)
│   ├── README_INTEGRATION.md                       # HMI ↔ Simulation integration guide
│   ├── css/styles.css                              # Dashboard styling
│   └── js/
│       ├── main.js & ui.js & config.js             # App lifecycle, UI rendering & config
│       └── communication/
│           ├── PlcClient.js                        # Live PLC/server communication client
│           └── MockClient.js                       # Offline mock client for UI testing
│
└── hospital_amr_v58_three_amr_stress_test/
    └── hospital_amr_v54_3amr_dynamic_fleet/        # Core Webots Simulation Package
        ├── VERSION.json                            # Build version metadata
        ├── V62_RETURN_BRIDGE_README.txt            # Return-flow bridge specification
        ├── V62_RETURN_BATTERY_TELEMETRY_README.txt # Battery telemetry schema & notes
        ├── worlds/
        │   └── hospital_world_v25.wbt              # 3D Hospital Webots world
        ├── controllers/
        │   ├── plc_brain/
        │   │   └── plc_brain.py                    # Supervisory PLC fleet coordinator
        │   └── amr_controller/
        │       ├── amr_controller.py               # Individual AMR control loop
        │       ├── navigation_planner.py           # Waypoint & path planning engine
        │       ├── return_planner.py               # Return-to-base planning logic
        │       ├── controller_logic_test.py        # Controller state-machine tests
        │       └── planner_test.py                 # Navigation planner unit tests
        └── runtime/                                # Live JSON IPC directories
            ├── commands/                           # AMR_1.json, AMR_2.json, AMR_3.json, session.json
            ├── states/                             # Live telemetry snapshots per AMR
            ├── job_requests/                       # Pending hospital delivery requests
            ├── traffic/                            # Multi-AMR traffic reservation files
            └── estop.json                          # Fleet-wide Emergency Stop state
```

---

## 🚀 Quick Start

### Prerequisites
- **Webots** (<!-- TODO: add exact version, e.g., R2023b / R2025a -->)
- **Python 3.13** (configured as the Webots Python controller interpreter)
- **Node.js** (v18+ recommended for `server.js`)
- **OpenPLC Editor / Runtime** (to load `OpenPLC_Hospital_AMR_PLC_V66_2_FULL.xml`)

### 1. Load the PLC Program *(Optional for Mock Mode)*
1. Open `Hospital_AMR/OpenPLC_Hospital_AMR_PLC_V66_2_FULL.xml` in **OpenPLC Editor**.
2. Compile and start the program on your **OpenPLC Runtime** (<!-- TODO: add Modbus/port info if applicable, e.g., localhost:502 -->).

### 2. Launch the Webots Hospital Simulation
- **Windows Quick Launch:** Double-click `Hospital_AMR_HMI_V62_RETURN_LIVE/START_WEBOTS.bat`
- **Manual Launch:** Open the following world directly in Webots and press **Play**:
  ```text
  Hospital_AMR/hospital_amr_v58_three_amr_stress_test/hospital_amr_v54_3amr_dynamic_fleet/worlds/hospital_world_v25.wbt
  ```

### 3. Start the Live Web HMI Server
```bash
cd Hospital_AMR/Hospital_AMR_HMI_V62_RETURN_LIVE
node server.js
```
Open your browser and navigate to `http://localhost:<!-- TODO: add port from server.js, e.g., 3000 or 8080 -->`.

> 💡 **Tip:** To test the HMI frontend without running Webots or OpenPLC, switch the communication client in `js/config.js` to use `MockClient.js`.

---

## 🧪 Testing & Verification

Run the offline controller and navigation planner test scripts directly with Python to verify routing and state-machine regression before running a full Webots stress test:

```bash
cd Hospital_AMR/hospital_amr_v58_three_amr_stress_test/hospital_amr_v54_3amr_dynamic_fleet/controllers/amr_controller

python planner_test.py
python controller_logic_test.py
```

Reference regression outputs are logged in `controller_regression_output.txt`.

---

## 📈 Engineering Evolution

This project went through rigorous iterative milestones documented across the repository's version logs (`v38_notes.txt` → `V62` → `V66.2`):

- **v25** — 3D Hospital World layout (`hospital_world_v25.wbt`)
- **v38 – v40** — Core navigation, controller stabilization, and traffic handling refinements
- **v54 – v58** — Dynamic 3-AMR fleet scaling and concurrent multi-robot stress testing
- **v62** — Autonomous return planner, battery telemetry bridge, and live Web HMI (`Hospital_AMR_HMI_V62_RETURN_LIVE`)
- **v66.2** — Full OpenPLC industrial logic integration (`OpenPLC_Hospital_AMR_PLC_V66_2_FULL.xml`)

---

## 👥 Contributors (Group 2)

| Member | Role & Contributions | GitHub |
| :--- | :--- | :--- |
| **Arnav Vadhera** | <!-- TODO: e.g., Fleet Controller, HMI Integration, OpenPLC --> | [@R1zE-Hackz](https://github.com/R1zE-Hackz) |
| **<!-- Teammate 2 -->** | <!-- TODO: Role --> | <!-- [@username](https://github.com/username) --> |
| **<!-- Teammate 3 -->** | <!-- TODO: Role --> | <!-- [@username](https://github.com/username) --> |

---

<div align="center">
  <sub>Built for our Hospital AMR Automation Final Project (Group 2) • Feel free to ⭐ the repo if you found the Webots + OpenPLC + HMI architecture helpful!</sub>
</div>
