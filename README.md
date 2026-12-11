
# Tamiya ADAS – LiDAR & Camera Sensor Fusion

A scale-vehicle Advanced Driver Assistance System (ADAS) prototype developed to explore pedestrian detection, distance estimation, multi-sensor perception, and obstacle-aware vehicle control.

The project integrates a camera and 2D LiDAR with an NVIDIA Jetson Orin Nano Super to demonstrate real-time perception and vehicle-level safety concepts.

## Project Overview

The objective was to develop a compact research platform for investigating how camera-based object detection and LiDAR measurements can work together to improve environmental perception.

The system detects pedestrians using a YOLO-based vision model, associates LiDAR measurements with image detections, estimates object distance, and applies obstacle-aware control logic to the RC vehicle.

## Hardware

- **Processing Unit:** NVIDIA Jetson Orin Nano Super Developer Kit (8GB)
- **Camera:** Logitech C920 webcam (1280 × 720)
- **LiDAR:** RPLIDAR A1M8 2D LiDAR
- **Vehicle:** Tamiya Toyota Rock Cruiser M/T (1:10 scale)
- **ESC:** Tamiya TEU-106BK
- **Controller:** Logitech F710 wireless gamepad
- **PWM Interface:** Arduino Nano for signal-level interfacing with the vehicle control electronics
- **Power:** UGREEN 20,000 mAh, 130 W power bank

## Software & Technologies

- Python 3.10
- OpenCV
- YOLOv8n
- NVIDIA TensorRT 10.3
- TensorRT FP16 inference
- NVIDIA JetPack 6.2.1
- Ubuntu 22.04
- RPLIDAR Python interface
- PWM-based vehicle control
- Multithreading

## System Architecture

```text
       Logitech C920 Camera
                 |
                 v
          Image Capture
                 |
                 v
          YOLOv8n Detection
                 |
                 |
                 v
RPLIDAR A1M8 ---> LiDAR Scan Processing
                 |
                 v
       Coordinate Transformation
                 |
                 v
       LiDAR-to-Camera Projection
                 |
                 v
       Detection Association
                 |
                 v
       Object Distance Estimation
                 |
                 v
        Safety Control Logic
                 |
                 v
          RC Vehicle / ESC
```

## Key Implementation

### 1. Pedestrian Detection

- Implemented pedestrian detection using YOLOv8n.
- Exported the model to TensorRT for NVIDIA Jetson deployment.
- Used FP16 inference to improve edge-device performance.
- Configured detection for the person class.

### 2. Camera Calibration

Camera calibration was performed using checkerboard images.

- Checkerboard internal corners: 7 × 7
- Square size: 63 mm
- Calibration images: 30
- Image resolution: 1280 × 720
- OpenCV RMS reprojection error: approximately 0.113 pixels

The reprojection error represents the calibration dataset and should not be interpreted as independent validation accuracy.

### 3. LiDAR–Camera Projection and Distance Estimation

LiDAR measurements were transformed into the camera coordinate system and projected onto the camera image.

The projected points were associated with YOLO detection bounding boxes to identify relevant LiDAR measurements corresponding to detected pedestrians.

This enabled distance estimation by combining camera-based object detection with LiDAR range information.

**Distance Estimation Result:**

The prototype achieved an observed distance estimation error of approximately **0.5 cm** during the conducted measurements.

This demonstrates the potential of camera–LiDAR association for accurate object-distance estimation in the tested scale-vehicle setup.

### 4. Vehicle Control

The vehicle supports manual operation through a wireless gamepad.

PWM signals are used to interface with the steering servo and electronic speed controller. LiDAR-based obstacle-distance logic was developed to support throttle reduction and emergency stopping behaviour.

### 5. Multithreaded Processing

To improve processing efficiency, the system uses separate background threads for:

- Camera capture
- LiDAR scanning
- Joystick input
- PWM control

The main processing loop performs object detection, sensor association, distance estimation, and visualisation.

## Software Architecture

The software is organised into functional components:

- `Config` – System parameters and configuration
- `SharedState` – Shared sensor and control data
- `PWMController` – Vehicle PWM output
- `JoystickController` – Gamepad input handling
- `SafetyController` – Obstacle-distance-based control logic
- `SensorController` – Sensor processing and coordination

## Performance

| Parameter | Result |
|---|---|
| Camera resolution | 1280 × 720 |
| Detection model | YOLOv8n |
| Inference optimisation | TensorRT FP16 |
| Processing platform | Jetson Orin Nano Super 8GB |
| Observed processing rate | Approximately 15–23 FPS |
| Observed distance estimation error | Approximately 0.5 cm |

Performance figures represent the tested configuration and are not guaranteed under all operating conditions.

## CAD & Mechanical Design

Custom mechanical components were designed to support the sensor and computing hardware.

The CAD work included:

- LiDAR and camera mounting platform
- Jetson protective enclosure
- Power bank enclosure

The mounting arrangement was designed to provide a stable sensor configuration for the vehicle prototype.

## Limitations

- This prototype uses a camera and 2D LiDAR; physical radar hardware was not integrated.
- The system was developed and tested on a 1:10 scale RC vehicle.
- Distance estimation is subject to sensor measurement and association uncertainty.
- The reported 0.5 cm error applies to the conducted measurements and should not be interpreted as guaranteed accuracy across all distances and environmental conditions.
- The prototype is intended for research and educational purposes, not road-certified automotive deployment.
- Results from the scale vehicle cannot be directly generalised to a full-size vehicle.

## Project Outcomes

The project provided practical experience in:

- Camera calibration and geometric projection
- LiDAR data processing
- YOLO-based object detection
- Sensor association and distance estimation
- NVIDIA Jetson edge deployment
- TensorRT model optimisation
- Multithreaded Python applications
- Embedded vehicle control and PWM interfacing
- Mechanical CAD and hardware integration

## Project Status

**Completed – M.Sc. Mechatronics Scientific Project**

Developed as a practical ADAS research prototype exploring camera–LiDAR perception and obstacle-aware control on a scale robotic vehicle.

## Author

**Rakesh Nuggehalli Ramesh**

M.Sc. Mechatronics  
Ravensburg-Weingarten University of Applied Sciences (RWU), Germany

[GitHub Profile](https://github.com/rakesh96-mec) | [LinkedIn](https://linkedin.com/in/rakesh-nuggehalli-ramesh-979566269)
