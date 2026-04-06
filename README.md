# R4Rover-Nano-ROS

# SENTINEL R4 PRO: Tesla Edition (300x200mm)
The **Sentinel R4 PRO** is a prestige autonomous mapping rover featuring Full Situational Awareness (FSA), real-time Tesla-inspired SLAM visualization, and an emotional AI core.
## 🏗️ Chassis & Geometry
- **Dimensions:** 300mm (Length) x 200mm (Width).
- **Drive System:** 4-Wheel Independent Drive.
- **Radar System:** Triple-Servo Scanning Radar with High-Res Periphery scanning.
- **Sensors:** 3x Ultrasonic Sonars + MPU6050 IMU for dead reckoning.
---
## 🎮 Navigation Modes
1.  **MANUAL:** Direct control via the Tesla Dashboard.
2.  **SENTINEL:** Full autonomous pathfinding and obstacle avoidance.
3.  **CHAOS:** Adaptive random roaming – the robot explores the room with organic, unpredictable movement.
4.  **STEALTH:** Silent guard duty. Servos lock in place, and the LED Matrix displays a scanning eye.
5.  **RECALL:** One-touch "Return to Home". The robot calculates the shortest path back to its origin `(0,0)`.
---
## 🤖 Emotional LED Matrix
The robot communicates its internal brain-state using the 12x8 LED matrix:
- 💖 **Heart:** Standard operation / Idle.
- 👁️ **Scanning Eye:** Appears in Stealth mode; the pupil physically follows the radar angle.
- 💢 **Chaos X:** Shows during Chaos mode.
- ⚠️ **Alert Pulse:** Flashes during emergency braking or evasion.
---
## 🔌 Sequential Wiring Guide (D0-D13)
*Clustered for discrete digital headers and 9g micro-servos.*
| Pin | Type | Component | 
| :---: | :--- | :--- |
| **D0-D3** | Motors | FL, RL, FR, RR |
| **D4-D5** | Sonar | Rear-Right (T/E) |
| **D6-D7** | Sonar | Rear-Left (T/E) |
| **D12-D13**| Sonar | Front (T/E) |
| **D9** | Servo | Front Radar |
| **D10** | Servo | Rear-Left Radar |
| **D11** | Servo | Rear-Right Radar |
---
## 📱 Tesla-Style Dashboard
1.  Connect to Wi-Fi: `SENTINEL-PRO` (Pass: `12345678`).
2.  Open Browser: `192.168.4.1`.
3.  **Features:** Real-time proximity arcs (White/Orange/Red), SLAM memory points, and live heading telemetry.
*Sentinel R4 Prestige Series - 2026*
