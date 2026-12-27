# 🤖 Bill-E — Autonomous Sumo Robot

**A lightweight, tractor-inspired autonomous sumo robot powered by ESP32-S3.**

Bill-E is an autonomous robotics project developed for a university sumo robot competition. It combines embedded systems, electronics, mechanical design, 3D modeling, sensor integration, and autonomous decision-making.

Designed with a custom tractor-inspired chassis, Bill-E focuses on compact construction, effective opponent detection, arena boundary avoidance, and high pushing capability.

---

## 📸 Project Gallery

### Bill-E — Robot Design

<table>
  <tr>
    <td align="center">
      <img src="https://github.com/user-attachments/assets/d821aaad-ed26-47d7-9a23-0a3ffbb88a6b" alt="IMG-20260704-WA0137" width="400" />
    </td>
    <td align="center">
      <img src="https://github.com/user-attachments/assets/37b5aae4-9640-4e57-8c43-f83675d1b0d8" alt="IMG-20260704-WA0129" width="400" />
    </td>
  </tr>
</table>

---


Watch Bill-E in action!

<table>
  <tr>
    <td align="center">
      <video src="https://github.com/user-attachments/assets/282f5199-3a82-4dd1-af3a-5dcbfffa63e8" width="400" controls></video>
      <br />
      <strong>Demo 1:</strong> Autonomous Sumo Robot
    </td>
    <td align="center">
      <video src="https://github.com/user-attachments/assets/687a2e75-8e75-4a44-847f-7485d76e6d3f" width="400" controls></video>
      <br />
      <strong>Demo 2:</strong> Autonomous Sumo Robot
    </td>
  </tr>
</table>

---

## 🚀 Key Features

- Fully autonomous robot operation.
- ESP32-S3-based embedded control system.
- Custom tractor-inspired mechanical structure.
- 3D-designed robot chassis.
- Multi-sensor environmental detection.
- Opponent detection and distance measurement.
- Arena edge detection and avoidance.
- Dual DC geared motor drive system.
- Real-time sensor-based decision-making.
- Magnetic motor encoder feedback.
- Compact and lightweight construction.

---

## 🛠️ Hardware Components

| Component | Quantity | Function |
|---|---:|---|
| ESP32-S3-N16R8 | 1 | Main microcontroller |
| TB6612FNG | 1 | Dual motor driver |
| JGY 370 GEAR MOTOR  | 2 | Robot movement |
| TCRT5000 | 5 | Arena edge detection |
| HC-SR04 | 1 | Ultrasonic distance measurement |
| VL53L0X ToF | 2 | Time-of-Flight distance sensing |
| MPU6050 | 1 | Accelerometer and gyroscope |
| AS5600 | 2 | Magnetic rotary encoders |

---

## ⚙️ Mechanical Design

Bill-E features a custom **tractor-inspired chassis architecture**, developed through 3D CAD modeling.

The mechanical structure was designed to provide a compact platform for integrating the motors, sensors, and electronic control system while supporting effective pushing performance.

### Mechanical Design Highlights

- Tractor-inspired chassis structure.
- Custom 3D CAD design.
- Integrated motor mounting.
- Compact electronics arrangement.
- Lightweight mechanical construction.
- Design focused on pushing performance.
  
### Structural Frame
- **Material:** Aluminium
- **Profile:** L-shaped aluminium angle bar (L-profile)
- **Dimensions:** 40 mm × 40 mm
- **Application:** Main chassis frame and structural support

### Performance Specifications

| Parameter | Value |
|---|---:|
| Robot Weight | 870 g |
| Reported Pushing Capability | 5+ kg |
| Mechanical Design | Tractor-inspired |
| Drive System | Dual DC geared motors |

*The pushing capability is a reported test result.*

---

## 💻 Software and Technologies

| Technology | Application |
|---|---|
| Arduino IDE | Development environment |
| Embedded C/C++ | Robot programming |
| ESP32-S3 | Main controller |
| I2C | Sensor communication |
| PWM | Motor speed control |
| Digital / Analog I/O | Sensor interfacing |

---

## 🧠 System Architecture

The ESP32-S3 acts as the central processing unit of Bill-E, coordinating sensor inputs and motor outputs.

### 1. Sensor Subsystem

Collects environmental and motion information using infrared sensors, ultrasonic sensing, ToF sensors, and an IMU.

### 2. Processing Subsystem

Processes sensor readings and determines suitable movement actions based on the autonomous control logic.

### 3. Motor Control Subsystem

Controls the two DC geared motors through the TB6612FNG motor driver.

### 4. Autonomous Decision-Making

Coordinates searching, opponent detection, attacking, and arena boundary avoidance.

---

## 🔄 Working Principle

Bill-E operates through a continuous sensing, processing, and control cycle.

1. Collect information from the connected sensors.
2. Monitor the competition arena boundaries.
3. Detect nearby objects and opponents.
4. Process sensor information using the ESP32-S3.
5. Determine the appropriate movement action.
6. Control the motors through the motor driver.
7. Repeat the process continuously.

---

## 📁 Repository Structure

```text
bill-e-autonomous-sumo-robot/
│
├── README.md
├── LICENSE
│
├── src/
│   └── Bill_E.ino
│
├── hardware/
│   ├── circuit_diagram.png
│   ├── wiring_diagram.png
│   └── components.md
│
├── 3d-model/
│   ├── CAD/
│   │   ├── STEP/
```

---

## 🏆 Competition Achievement

The project demonstrates practical engineering skills in:

- Embedded systems development.
- Electronics and hardware integration.
- Mechanical design and 3D modeling.
- Sensor interfacing.
- Autonomous robotics.
- Motor control and system optimization.

---

## 🔮 Future Improvements

- Advanced sensor fusion.
- Improved opponent detection reliability.
- More optimized autonomous decision-making.
- Improved movement accuracy.
- Enhanced real-time performance monitoring.

---

## 📜 License

See the [LICENSE](LICENSE) file for licensing and usage information.

---

**Bill-E — Lightweight Design. Powerful Performance. Autonomous Intelligence. 🤖**
