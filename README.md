# FEDS: Autonomous VTOL Drone for Fire Detection

## Overview
This project involves the design and implementation of an **Autonomous VTOL (Vertical Take-Off and Landing) Tricopter** optimized for real-time fire detection.

## Key Features
- **MBSE Architecture**: System designed using **SysML (Papyrus)** and **Capella (Arcadia)** for full traceability of requirements.
- **Flight Control**: Custom dual-core **ESP32** flight controller with **FreeRTOS** (250Hz loop) and **Kalman Filters** for sensor fusion. Achieved 25% higher efficiency than standard quadcopters.
- **Edge AI Vision**: Deployed a quantized **YOLOv8 Nano** model for real-time fire and smoke detection.
- **Ground Control**: Custom **Flask/React** Ground Control Station for low-latency video streaming and telemetry.

## Structure
- `code/`: Source code for the flight controller and embedded systems.
- `fire detection/`: AI models and training scripts (YOLOv8).
- `dashboard/`: Ground Control Station (Frontend/Backend).
- `MBSE/`: Model-Based Systems Engineering files.
- `DSP/`: Digital Signal Processing modules.

## Tech Stack
- **Hardware**: ESP32, Tricopter Frame, Sensors (IMU, GPS)
- **Software**: C++ (FreeRTOS), Python (Flask, YOLOv8), React, SysML/Capella
