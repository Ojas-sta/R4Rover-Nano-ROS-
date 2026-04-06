# 🛰️ R4Rover (Nano-ROS Edition)
### *A Self-Contained Real-Time Autonomous Robotics Stack for Arduino R4 WiFi*
**R4Rover (Nano-ROS)** is an advanced, fully autonomous robotics architecture designed to bring ROS-like navigation capabilities to the constraints of an Arduino UNO R4 WiFi. Unlike traditional micro-ROS implementations that require an external PC-side agent, **Nano-ROS** runs the entire perception-planning-control loop locally on the Renesas RA4M1 processor.
---
## 🧠 Core Architecture: The "Split-Brain" System
The system leverages the dual-processor nature of the R4 WiFi to ensure real-time safety without sacrificing high-bandwidth telemetry.
1.  **RA4M1 (The Real-Time Pilot):**
    - **Frequency:** 1kHz Deterministic Control Loop.
    - **Responsibility:** Soft-PWM motor control, Interrupt-driven Sonar processing, IMU Dead Reckoning, and Time-To-Collision (TTC) safety decisions.
    - **Protocol:** Critical safety code is non-blocking and uses hardware interrupts to ensure zero-jitter motor timing.
2.  **ESP32-C3 (The Ghost-UI Host):**
    - **Responsibility:** Manages the Web Dashboard, Persistence of SLAM data, and BLE Telemetry.
    - **Isolation:** The ESP32 handles all networking (TCP/IP/JSON) asynchronously, ensuring a network lag spike never causes the RA4M1 to pause its control loop.
---
## 🚀 Key Features
### 1. Physics-Aware TTC (Time-To-Collision)
Instead of simple distance-based stopping, Nano-ROS calculates the **Approach Velocity** ($dv/dt$) to predict a collision window.
- **Braking:** If $TTC < 0.5s$, the system triggers an emergency override, regardless of the current command.
- **Evasion:** The rover calculates the "Future Safe Distance" across its front-left and front-right arcs to choose the trajectory with the maximum predicted clearance.
### 2. Nano-SLAM (On-Chip Dead Reckoning)
A lightweight SLAM implementation that fuses:
- **Gyro Integration:** High-precision yaw tracking via the MPU6050.
- **Velocity Odometry:** Theoretical displacement tracking based on motor duty cycles.
- **Occupancy Grid:** A 32×32 spatial memory stored in RA4M1 SRAM to track visited regions and obstacles.
### 3. Ghost Mode (Explainable AI)
The web dashboard features a **Ghost View** that renders the rover's intent:
- **Intent Vectors:** Shows where the rover *plans* to go before it moves.
- **Risk Heatmap:** Visualizes the collision risk gradients across the sensor field.
- **Reasoning Engine:** Displays the "Why" behind every decision (e.g., `TRAP_DETECTED`, `EVALUATING_EVASION`, `RECALL_ACTIVE`).
### 4. Anti-Trap & Loop Recovery
Sophisticated logic to detect when the rover is stuck in an infinite oscillation or a "Dead End" trap:
- Monitors **Steering Variance** vs. **Displacement progress**.
- Triggers a **Deterministic Recall** (backtracking) or a randomization burst to escape environmental traps.
---
## 📡 Connectivity & Control
- **Web Dashboard:** Tesla-Style UI accessible at `192.168.4.1` featuring real-time radar arcs and joystick control.
- **BLE Telemetry:** Support for Nordic UART (GamePad/Plotter) apps for mobile tuning.
- **Calibration Wizard:** Mandatory hand-wave calibration sequence to ensure sensor health before autonomous arming.
---
## 🛠️ Port Mapping (Discrete Header)
| System | Pins | Logic |
| :--- | :---: | :--- |
| **Drive Motors** | D0, D1, D2, D3 | AWD Soft-PWM (Pins 0-3) |
| **Sonar Stack** | D12-13 (F), D6-7 (L), D4-5 (R) | ISR-Driven Echo (Non-blocking) |
| **Pan Servos** | D9 (F), D10 (RL), D11 (RR) | Auxiliary Sweep Vision |
| **Telemetry** | SCL/SDA, Serial2 | I2C IMU + ESP32 Bridge |
---
*Developed for the R4 Prestige Series - 2026*
