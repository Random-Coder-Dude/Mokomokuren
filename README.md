# Mokomokuren — System Architecture Specification

## 1. Overview

Mokomokuren is a standalone binocular, optical see-through AR system designed for FRC.

Its primary purpose is to:
1. Determine the wearer's position and orientation on the field.
2. Obtain the robot's position through NetworkTables.
3. Determine whether the robot is occluded by known field geometry.
4. Project the robot's bounding box into each eye's display.
5. Render the resulting geometry on two independent OLED displays.

The system consists of three primary subsystems:

- **Computer:** Vision processing, localization, sensor fusion, NetworkTables, geometry, and projection.
- **ESP32:** IMU acquisition, USB communication, framebuffer generation, and OLED management.
- **Optical assembly:** Two OLEDs, two beam splitters/prisms, and lenses.

The robot hardware remains completely independent.

---

# 2. Hardware Architecture

## 2.1 USB Topology

A USB hub IC connects the computer to the camera and ESP32.

```text
                  COMPUTER
                      |
                  USB UPSTREAM
                      |
                  USB HUB IC
                   /      \
                  /        \
             USB CAMERA   ESP32
                            |
                          IMU
                            |
                      SHARED SPI
                       /       \
                  OLED LEFT  OLED RIGHT
                       |       |
                    PRISM    PRISM
                       |       |
                     LENS     LENS
                       |       |
                    LEFT EYE RIGHT EYE
```

### USB Connections

- Computer: USB host.
- Camera: USB device.
- ESP32: USB device.
- Hub IC: Multiplexes the downstream USB connections.

The camera must have a USB-capable interface. A raw OV-series image sensor generally requires a separate USB bridge or camera interface.

## 2.2 OLED Hardware

Two independent 72×40 OLED displays.

Each display has six pins:

- Five shared connections.
- One independent chip-select/enable connection.

Shared signals include the display data and clock lines, ground, and applicable controller signals.

The two displays share the SPI bus but retain independent display memory.

Assuming active-low chip select:

| State | CS Left | CS Right |
|---|---|---|
| Idle | HIGH | HIGH |
| Write left | LOW | HIGH |
| Between writes | HIGH | HIGH |
| Write right | HIGH | LOW |
| Idle | HIGH | HIGH |

---

# 3. Computer Software Architecture

The computer runs a Python application.

It is responsible for all spatial calculations and high-level intelligence.

The application is divided into asynchronous input tasks and a 60 Hz main processing pipeline.

## 3.1 Camera Acquisition Task

**Purpose:** Maintain the newest available camera frame.

Initialization:
1. Open camera device.
2. Configure resolution and frame rate.
3. Configure exposure and pixel format.
4. Initialize reusable frame buffers.
5. Start acquisition.

Every acquisition iteration:

1. Request the next frame.
2. Retrieve image data.
3. Record capture timestamp.
4. Replace the previous unread frame.
5. Repeat.

Use a latest-frame buffer rather than an accumulating FIFO queue.

This prevents vision processing from falling behind camera acquisition.

## 3.2 IMU Reception Task

**Purpose:** Receive IMU telemetry from the ESP32.

Incoming measurements:

- Accelerometer.
- Gyroscope.
- Optional onboard orientation estimate.
- Sensor timestamp.
- Sample sequence information.

Every iteration:

1. Read incoming USB bytes.
2. Parse telemetry packet.
3. Validate packet structure.
4. Extract measurements.
5. Associate timestamp.
6. Update timestamped IMU history.

Preserve a short history of samples for sensor fusion.

## 3.3 NetworkTables Reception Task

**Purpose:** Receive the robot's pose.

The Python application connects to NT4 and subscribes to the robot pose topic.

For every update:

1. Receive pose.
2. Extract position.
3. Extract orientation.
4. Associate timestamp.
5. Store newest valid pose.

The robot pose and glasses pose are independent measurements from separate hardware systems.

The robot's pose is not automatically fed into the glasses localization estimator.

---

# 4. Computer Main Pipeline

**Target frequency: 60 Hz**

Each iteration should execute the following stages.

## Stage 1 — Acquire Inputs

Retrieve:

- Newest unread camera frame.
- Timestamped IMU measurements.
- Latest robot pose from NT4.

Take consistent snapshots of these inputs.

If no new camera frame exists, the estimator can still propagate using IMU measurements.

## Stage 2 — AprilTag Detection

Process the camera image.

1. Detect AprilTag candidates.
2. Identify tag IDs.
3. Extract image-space corners.
4. Match IDs against known field-layout coordinates.
5. Reject invalid detections.

The result is a set of correspondences:

```text
Known 3D field coordinates
          |
          v
Observed 2D image coordinates
```

## Stage 3 — Inverse PnP

Use PnP to estimate camera pose relative to the field.

Conceptually:

```text
Known field geometry
        +
Observed image coordinates
        |
        v
      PnP
        |
        v
Camera pose estimate
```

Required calibration:

- Camera intrinsic matrix.
- Lens distortion coefficients.
- AprilTag dimensions.
- Camera-to-IMU extrinsic transform.

Possible implementation: OpenCV `solvePnP` or an appropriate PhotonVision pose-estimation interface.

## Stage 4 — IMU Fusion

Use an EKF or error-state EKF (ESKF).

A possible nominal state:

\[
x =
\begin{bmatrix}
p_x&p_y&p_z&
v_x&v_y&v_z&
q_w&q_x&q_y&q_z&
b_g&b_a
\end{bmatrix}^{T}
\]

Where:

- \(p\): Position.
- \(v\): Velocity.
- \(q\): Orientation quaternion.
- \(b_g\): Gyroscope bias.
- \(b_a\): Accelerometer bias.

The error-state representation should use a three-dimensional orientation error.

### Prediction

- Integrate gyroscope measurements.
- Integrate acceleration.
- Compensate for gravity.
- Transform acceleration into field coordinates.
- Update velocity and position.
- Propagate covariance.

### Correction

- Receive PnP pose measurement.
- Calculate innovation.
- Evaluate measurement covariance.
- Apply EKF correction.
- Update covariance.

Output:

```text
Estimated glasses pose
Estimated velocity
Estimated orientation
State covariance
```

AprilTag observations constrain positional drift from IMU integration.

## Stage 5 — Read Robot Pose

Read the newest valid robot pose from NT4.

Validate:

- Pose validity.
- Timestamp freshness.
- Coordinate frame convention.

Represent the robot pose as:

\[
T_{\text{field}\rightarrow\text{robot}}
\]

## Stage 6 — Calculate Relative Transform

The computer now has both glasses and robot poses in field coordinates.

Calculate:

\[
T_{\text{glasses}\rightarrow\text{robot}}
=
T_{\text{field}\rightarrow\text{glasses}}^{-1}
T_{\text{field}\rightarrow\text{robot}}
\]

This gives the robot's position and orientation relative to the glasses.

Individual left and right eye transforms are calculated using calibrated eye offsets.

## Stage 7 — Occlusion Calculation

The system knows:

- Glasses position.
- Robot position and bounding geometry.
- Exact field geometry.

Construct a ray:

\[
R(t)=P_{\text{eye}}+t\mathbf d
\]

Where:

\[
\mathbf d =
\frac{P_{\text{target}}-P_{\text{eye}}}
{\|P_{\text{target}}-P_{\text{eye}}\|}
\]

Raycast against the modeled field geometry.

If an intersection occurs before the robot, the modeled geometry occludes the robot.

Possible classifications:

- Fully visible.
- Partially occluded.
- Fully occluded.

Multiple rays can be used to evaluate different portions of the robot's bounding volume.

## Stage 8 — Stereo Projection

Represent the robot as a 3D bounding box with eight vertices.

Transform vertices into each eye's coordinate frame.

Project independently:

\[
P_{L,i}=\Pi_L(T_LP_i)
\]

\[
P_{R,i}=\Pi_R(T_RP_i)
\]

Quantize coordinates into the 72×40 display coordinate system.

Output:

- Eight left-eye vertices.
- Eight right-eye vertices.

The computer performs all 3D geometry and projection.

The ESP32 only receives screen-space coordinates.

## Stage 9 — Packet Generation

If the robot is occluded:

1. Encode eight left-eye vertices.
2. Encode eight right-eye vertices.
3. Add packet identification and sequence information.
4. Transmit over USB.

If nothing needs to be displayed, transmit a reserved empty-frame packet.

No application-level acknowledgment is required.

## Stage 10 — Repeat

Schedule the next iteration using a monotonic 60 Hz deadline.

Avoid accumulating obsolete work if an iteration overruns.

---

# 5. Computer-to-ESP32 Protocol

The computer transmits geometry, not complete framebuffers.

The ESP32 generates pixels.

## 5.1 Coordinate Encoding

Display resolution:

\[
72\times40
\]

Coordinate requirements:

| Coordinate | Range | Bits |
|---|---|---|
| X | 0–71 | 7 |
| Y | 0–39 | 6 |

Each vertex:

\[
7+6=13\text{ bits}
\]

Eight vertices per eye:

\[
8\times13=104\text{ bits}
\]

Both eyes:

\[
2\times104=208\text{ bits}
\]

This is 26 bytes of tightly packed vertex data.

Alternatively, use one byte per coordinate:

\[
8\times2\times2=32\text{ bytes}
\]

The byte-aligned format is simpler to encode and decode.

## 5.2 Packet Structure

Proposed fields:

| Field | Purpose |
|---|---|
| Header | Packet identification |
| Sequence ID | Identify successive frames |
| Flags | Reserved for future use |
| Left vertices | Eight X/Y pairs |
| Right vertices | Eight X/Y pairs |

No application-level CRC.

USB already provides link-level error detection and reliable delivery for applicable transfer types.

However, USB CDC is a byte stream. The application must reconstruct complete packets independently of USB read boundaries.

## 5.3 Empty Frame

Reserve a distinctive packet representation for an empty frame.

Example packet types:

```text
FRAME_CUBE
FRAME_EMPTY
```

`FRAME_EMPTY` instructs the ESP32 to clear both displays.

The empty packet is a valid protocol message, not a transmission error.

---

# 6. ESP32 Firmware Architecture

The ESP32 handles hardware and display rendering.

Its responsibilities:

1. IMU acquisition.
2. USB communication.
3. Packet parsing.
4. Framebuffer generation.
5. Bresenham line rasterization.
6. OLED management.

Use FreeRTOS to separate these responsibilities.

## 6.1 Task 1 — USB Display Receiver

**Trigger:** Incoming USB data.

Initialization:

- Initialize USB device interface.
- Allocate receive buffers.
- Initialize packet parser.

Every iteration:

1. Read incoming bytes.
2. Append bytes to parser buffer.
3. Identify complete packets.
4. Validate header.
5. Validate packet length.
6. Extract sequence ID.
7. Identify packet type.
8. Submit valid packet to renderer.

Malformed packets are discarded.

This task handles communication only.

## 6.2 Task 2 — IMU Acquisition

**Target:** Approximately 100 Hz initially, subject to sensor configuration.

Every iteration:

1. Read accelerometer.
2. Read gyroscope.
3. Read temperature if needed.
4. Obtain timestamp.
5. Construct IMU sample.
6. Publish sample to shared buffer or telemetry queue.
7. Repeat.

Use timestamps from a monotonic ESP32 timer.

## 6.3 Task 3 — USB Telemetry

Every time an IMU sample is available:

1. Retrieve newest unsent sample.
2. Serialize measurements.
3. Include timestamp.
4. Include sample sequence number.
5. Write telemetry to USB.
6. Repeat.

Coordinate USB access with the display receiver according to the selected USB stack.

USB supports simultaneous host-to-device and device-to-host communication.

## 6.4 Task 4 — Display Renderer

**Trigger:** A completed valid display packet.

### Empty Frame

1. Clear left framebuffer.
2. Clear right framebuffer.
3. Submit cleared buffers to OLED switcher.

### Normal Frame

1. Decode eight left-eye vertices.
2. Decode eight right-eye vertices.
3. Clear both framebuffers.
4. Iterate through fixed cube edge list.
5. Retrieve endpoints for each edge.
6. Run Bresenham line algorithm.
7. Set framebuffer pixels.
8. Repeat for the other eye.
9. Submit completed framebuffers to OLED switcher.

The ESP32 does not calculate:

- 3D transformations.
- Perspective projection.
- PnP.
- Field geometry.
- Raycasting.
- Sensor fusion.

It only connects screen-space points.

### Cube Edge Table

```text
0-1
1-2
2-3
3-0

4-5
5-6
6-7
7-4

0-4
1-5
2-6
3-7
```

Every edge uses the same drawing operation.

Use two framebuffers and a synchronized handoff to prevent rendering and SPI transmission from accessing the same buffer simultaneously.

## 6.5 Task 5 — OLED Switcher

**Purpose:** Manage both OLED displays over shared SPI.

Assuming active-low chip select:

1. Ensure both CS lines are HIGH.
2. Pull CS_LEFT LOW.
3. Write left framebuffer.
4. Pull CS_LEFT HIGH.
5. Pull CS_RIGHT LOW.
6. Write right framebuffer.
7. Pull CS_RIGHT HIGH.
8. Return to idle.

Each OLED retains its own display memory.

The OLED switcher owns the SPI bus during transfers.

Verify actual controller pin assignments and CS polarity against the module datasheets.

---

# 7. Timing Model

## Computer

| Task | Frequency |
|---|---|
| Camera acquisition | Camera-dependent |
| IMU reception | Approximately 100 Hz initially |
| NT4 reception | Event-driven |
| Main localization/rendering loop | 60 Hz |
| USB display transmission | Once per generated frame |

## ESP32

| Task | Frequency |
|---|---|
| IMU acquisition | Sensor-dependent |
| IMU USB transmission | As samples become available |
| Display USB reception | Event-driven |
| Framebuffer generation | Once per valid display packet |
| OLED switching | Once per completed stereo frame |

The computer and ESP32 operate asynchronously.

The computer generates display state at 60 Hz, while the ESP32 independently acquires and publishes IMU measurements.

---

# 8. Error Handling

| Failure | Response |
|---|---|
| Camera processing falls behind | Latest-frame buffer |
| IMU samples arrive out of order | Timestamped history |
| Robot pose becomes stale | Reject stale telemetry |
| PnP produces bad pose | Innovation gating |
| USB packet incomplete | Wait for remaining bytes |
| USB packet malformed | Discard packet |
| Renderer modifies framebuffer during SPI | Double buffering |
| Target disappears | Empty-frame packet |
| Computer disconnects | ESP32 watchdog clears displays |

The watchdog should prevent an old robot outline from remaining visible indefinitely after the computer disconnects.

---

# 9. Suggested Project Structure

## Python Computer Application

```text
mokumokuren/
│
├── main.py
│
├── hardware/
│   ├── camera.py
│   ├── esp32.py
│   └── nt4.py
│
├── vision/
│   ├── april_tags.py
│   ├── pnp.py
│   └── camera_calibration.py
│
├── localization/
│   ├── eskf.py
│   ├── state.py
│   ├── process_model.py
│   └── measurement_model.py
│
├── geometry/
│   ├── transforms.py
│   ├── field.py
│   ├── raycast.py
│   └── bounding_box.py
│
├── rendering/
│   ├── projection.py
│   ├── stereo.py
│   └── packet_encoder.py
│
└── config/
    ├── camera.json
    ├── imu.json
    └── field.json
```

## ESP32 Firmware

```text
firmware/
│
├── src/
│   ├── main.cpp
│   │
│   ├── usb/
│   │   ├── USBReceiver.cpp
│   │   ├── USBTransmitter.cpp
│   │   └── PacketParser.cpp
│   │
│   ├── imu/
│   │   ├── IMU.cpp
│   │   └── IMUSampler.cpp
│   │
│   ├── display/
│   │   ├── Framebuffer.cpp
│   │   ├── Renderer.cpp
│   │   ├── Bresenham.cpp
│   │   └── OLEDSwitcher.cpp
│   │
│   └── protocol/
│       ├── Packet.cpp
│       └── Coordinates.cpp
│
└── include/
```

---

# 10. Development Order

Recommended implementation sequence:

1. **ESP32 + OLEDs:** Get independent images working over shared SPI.
2. **USB protocol:** Send eight arbitrary vertices per eye from the computer.
3. **Rasterizer:** Implement cube rendering using Bresenham.
4. **IMU:** Establish timestamped sensor telemetry.
5. **Camera:** Implement AprilTag detection and PnP.
6. **Localization:** Implement and validate ESKF.
7. **NT4:** Integrate robot pose.
8. **Geometry:** Implement field raycasting.
9. **Stereo projection:** Generate independent left/right coordinates.
10. **Optics:** Integrate OLEDs, prisms, and lenses into the glasses assembly.

## Final Design Principle

Mokomokuren deliberately separates spatial intelligence from embedded hardware.

**Computer:**
- Understands the field.
- Understands the glasses' pose.
- Understands the robot's pose.
- Performs sensor fusion.
- Performs occlusion testing.
- Calculates stereo projections.

**ESP32:**
- Reads the IMU.
- Communicates over USB.
- Receives screen-space vertices.
- Rasterizes cube edges.
- Updates OLEDs.

**Optical assembly:**
- Presents independent left/right images to the wearer.

The ESP32 has no knowledge of the FRC field, robot coordinate system, PnP, or EKF. It is a deterministic embedded display controller.

The computer owns the intelligence; the ESP32 owns the peripherals.
