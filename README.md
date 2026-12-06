# ⚡ Intelligent Voltage Spike Detector & Surge Protection System

[![Live Simulation](https://img.shields.io/badge/LIVE_INTERACTIVE_SIMULATION-Launch_Demo-E3381B?style=for-the-badge&logo=netlify&logoColor=white)](https://inspiring-daffodil-416b28.netlify.app/)
[![Hardware](https://img.shields.io/badge/Hardware-Tang_Nano_9K_FPGA-0F372B?style=for-the-badge)](#)
[![PCB Design](https://img.shields.io/badge/EDA-KiCad_PCB-1E40AF?style=for-the-badge)](#)

> 🚀 **[CLICK HERE TO LAUNCH THE LIVE INTERACTIVE SIMULATION](https://inspiring-daffodil-416b28.netlify.app/)** — *Experience real-time spike injection, multi-stage protection tripping, and live system telemetry directly in your browser.*

---

## 📌 Overview
An embedded **Voltage Spike Detection & Active Surge Protection System** built with a Tang Nano 9K FPGA, ADS1115 ADC, ACS712 current sensor, and A7670C SIM module[span_4](start_span)[span_4](end_span). It continuously monitors supply lines in real time, detects high-speed transient overvoltage surges, isolates downstream loads via 5V relay modules, and dispatches instant emergency alerts[span_5](start_span)[span_5](end_span).

---

## 🔧 Hardware Prototype & Operating States

### Labeled Hardware Architecture
<img src="docs/labeled_prototype.jpeg" alt="Labeled Hardware Prototype" width="600"/>

### Real-Time System States
| Normal State | Warning State | Tripped State |
| :---: | :---: | :---: |
| <img src="docs/normal_state.jpeg" alt="Normal State" width="240"/> | <img src="docs/warning_state.jpeg" alt="Warning State" width="240"/> | <img src="docs/docs/tripped.jpg.jpeg" alt="Tripped State" width="240"/> |
| *Nominal line voltage; load active* | *Elevated transient threshold detected* | *Surge trip; relay cut off & alert sent* |

---

## 🖥️ KiCad Schematic & PCB Design

### KiCad Schematic & Layout (1:1 View)
| Schematic Capture | PCB Layout |
| :---: | :---: |
| <img src="docs/kicad_img.jpeg" alt="KiCad View 1" width="260" height="260"/> | <img src="docs/kicad_img2.png" alt="KiCad View 2" width="260" height="260"/> |

### 3D PCB Render
<img src="docs/pcb_3d.jpeg" alt="3D PCB Render" width="520"/>

---

## ⚙️ Key Features
* **High-Speed Transient Sensing:** Continuously samples voltage and current via precision sensing modules and ADS1115 ADC[span_6](start_span)[span_6](end_span).
* **Three-Tier Protection State Machine:** Smoothly transitions across **Normal**, **Warning**, and **Tripped** states with visual LED/display indicators[span_7](start_span)[span_7](end_span).
* **Hardware Load Isolation:** Electromechanical 5V relay modules disconnect protected loads during high-voltage surge events[span_8](start_span)[span_8](end_span).
* **Instant Emergency Alerts:** Integrated A7670C SIM module places automated emergency call alerts upon critical surge trips[span_9](start_span)[span_9](end_span).
* **Interactive Web Simulator:** Hosted simulation at [inspiring-daffodil-416b28.netlify.app](https://inspiring-daffodil-416b28.netlify.app/) allowing real-time fault testing in any browser[span_10](start_span)[span_10](end_span).

---

## 📂 Repository Structure
```text
├── codes/                  # FPGA Verilog RTL & control firmware
├── docs/                   # Hardware prototype photos, state captures & KiCad renders
│   ├── kicad_img1.png
│   ├── kicad_img2.jpg
│   ├── pcb_3d.jpg
│   ├── labeled_prototype.jpg
│   ├── normal_state.jpg
│   ├── warning_state.jpg
│   └── tripped_state.jpg
└── README.md
