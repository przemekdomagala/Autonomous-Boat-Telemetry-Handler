# Autonomous-Boat-Telemetry-Handler

Onboard ROS 2 workspace for the **Barka** autonomous solar boat (AGH Solar Boat). This package bridges boat sensor data to the remote telemetry platform:

- **`telemetry_handler`** - subscribes to ROS 2 topics (CAN bus, GNSS, IMU, obstacles, mission state) and publishes structured JSON telemetry over MQTT.
- **`barka_system_simulator`** - generates synthetic boat data for development and testing, or runs in partial real-data mode.
- **`webrtc_client`** - subscribes to the ZED stereo camera ROS image topic and streams JPEG frames to a WebRTC signaling server.

The downstream platform that consumes this data is [**Autonomous-Boat-Telemetry**](https://github.com/AGH-Solar-Boat/Autonomous-Boat-Telemetry) - a FastAPI + TimescaleDB + React stack that stores and visualizes all telemetry in real time.

---

## Architecture

```
┌───────────────────────────────────────────────────────────────────┐
│                      Onboard ROS 2                                │
│                                                                   │
│  CAN bus ──► /from_can_bus ──┐                                    │
│  GNSS ──────► /gnss ─────────┤                                    │
│  IMU ───────► /imu/data ──────┤                                    │
│  Velocity ──► /filter/* ─────┤──► telemetry_handler ──► MQTT /boat/*
│  Heading ───► /filter/* ─────┤         (C++)                      │
│  State ─────► /state ────────┤                                    │
│  Obstacles ─► /fused_detection┘                                   │
│                                                                   │
│  ZED camera ─► /zed/.../image_rect_color                          │
│                         │                                         │
│                         └──► webrtc_client ──► WebRTC signaling   │
│                               (Node.js)        /ws/signaling      │
└───────────────────────────────────────────────────────────────────┘

                             ▼ MQTT /boat/*        ▼ WebRTC frames
              ┌──────────────────────────────────────────────┐
              │         Autonomous-Boat-Telemetry             │
              │  FastAPI · TimescaleDB · React Dashboard      │
              └──────────────────────────────────────────────┘
```

---

## Repository Structure

```
Autonomous-Boat-Telemetry-Handler/
├── ros_interfaces/               # Custom ROS 2 message definitions
│   └── msg/
│       ├── Detection.msg         # Perception detection (obstacle, buoy, etc.)
│       ├── State.msg             # Mission/state machine state
│       └── VectorOfDetections.msg
│
├── telemetry_handler/            # Core MQTT bridge node (C++)
│   ├── include/
│   │   ├── telemetry_handler.hpp
│   │   ├── bms_mqtt_builder.hpp  # Battery JSON builder
│   │   ├── position_mqtt_builder.hpp
│   │   ├── mode_mqtt_builder.hpp
│   │   ├── obstacle_mqtt_builder.hpp
│   │   ├── thrusters_mqtt_builder.hpp
│   │   └── acceleration_mqtt_builder.hpp
│   └── src/
│       ├── node.cpp
│       └── telemetry_handler.cpp
│
├── barka_system_simulator/       # Data simulator
│   ├── launch/
│   │   ├── barka_telemetry_system.launch.py   # Full simulation
│   │   └── barka_real_system.launch.py        # Real boat + partial sim
│   └── src/
│       ├── node.cpp
│       └── barka_system_simulator.cpp
│
└── webrtc_client/                # ZED camera → WebRTC sender (Node.js)
    ├── ros-server.js
    └── start_ros_server.sh
```

---

## Prerequisites

| Dependency | Notes |
|------------|-------|
| ROS 2 (Humble or later) | `rclcpp`, `sensor_msgs`, `geometry_msgs`, `can_msgs` |
| Eclipse Paho MQTT C++ | `libpaho-mqttpp3-dev` + `libpaho-mqtt3as-dev` |
| Node.js v22 | For `webrtc_client` only |
| ZED SDK + `zed_ros2_wrapper` | For live camera streaming |
| `can-msgs` submodule | Barka CAN DBC codec - **must be initialized before building** |

### Initialize the CAN submodule

```bash
git submodule update --init
```

This pulls the Barka CAN DBC definitions (`barka.h`, `barka.c`) required to compile both C++ packages.

---

## Configuration

Create an `env_setup.sh` file in the workspace root (it is gitignored) and export the following variables:

```bash
# env_setup.sh

# MQTT broker (SSL, required)
export MQTT_HOST="broker.hivemq.com"       # or your private broker
export MQTT_USERNAME="your_username"       # optional
export MQTT_PASSWORD="your_password"       # optional

# Optional topic prefix - all /boat/* topics become {TOPIC_HASH}/boat/*
export TOPIC_HASH=""

# WebRTC signaling server URL (defaults to ws://localhost:8000/ws/signaling)
export SIGNALING_SERVER="ws://<telemetry-backend-host>:8000/ws/signaling"
```

> The launch files source this file automatically before starting nodes.

---

## Building

```bash
# From your ROS 2 workspace root (e.g. ~/ros2_ws)
colcon build --packages-select ros_interfaces telemetry_handler barka_system_simulator
source install/setup.bash
```

For `webrtc_client`:

```bash
cd webrtc_client
npm install
```

---

## Running

### Simulation mode (no real hardware)

Publishes synthetic telemetry for all topics at 10 Hz. Useful for testing the full pipeline end-to-end with [Autonomous-Boat-Telemetry](https://github.com/AGH-Solar-Boat/Autonomous-Boat-Telemetry).

```bash
ros2 launch barka_system_simulator barka_telemetry_system.launch.py
```

Simulated starting position: **50.049683°N, 19.944544°E** (Kraków).

### Real boat mode (hardware attached)

Only simulates `/state` and `/fused_detection`; expects real CAN bridge, GNSS, and IMU.

```bash
ros2 launch barka_system_simulator barka_real_system.launch.py
```

### ZED camera streaming

Ensure the ZED ROS 2 wrapper is running, then:

```bash
bash webrtc_client/start_ros_server.sh
```

The script connects to the configured `SIGNALING_SERVER` as a `sender` peer and begins streaming camera frames.

---

## MQTT Topics & Payload Schemas

All topics are published with **QoS 1** over TLS (port 8883). Timestamps are ISO 8601 UTC strings.

| Topic | Description | JSON fields |
|-------|-------------|-------------|
| `/boat/battery` | Battery voltages | `timestamp`, `left_battery_voltage`, `right_battery_voltage`, `central_battery_voltage` (V) |
| `/boat/position` | GPS position + heading | `timestamp`, `latitude`, `longitude`, `heading` (°) |
| `/boat/mode` | Operational mode | `timestamp`, `mode` (`OFF` \| `MANUAL` \| `AUTO`) |
| `/boat/obstacle` | Fused obstacle detection | `timestamp`, `latitude`, `longitude`, `distance` (m) |
| `/boat/mission` | Mission state | `timestamp`, `description` (string) |
| `/boat/thrusters_input` | Motor setpoints | `timestamp`, `left_thruster`, `right_thruster` (−100..100%) |
| `/boat/acceleration` | IMU acceleration | `timestamp`, `acceleration` (m/s²) |
| `/boat/velocity` | Filtered speed | `timestamp`, `velocity` (m/s) |

If `TOPIC_HASH` is set, all topics are prefixed: `{TOPIC_HASH}/boat/battery`, etc.

### Example payloads

```json
{ "timestamp": "2026-07-09T11:00:00Z", "left_battery_voltage": 48.2, "right_battery_voltage": 47.8, "central_battery_voltage": 48.0 }
{ "timestamp": "2026-07-09T11:00:00Z", "latitude": 50.049683, "longitude": 19.944544, "heading": 45.0 }
{ "timestamp": "2026-07-09T11:00:00Z", "mode": "AUTO" }
{ "timestamp": "2026-07-09T11:00:00Z", "latitude": 50.051, "longitude": 19.945, "distance": 8.5 }
{ "timestamp": "2026-07-09T11:00:00Z", "description": "NAVIGATION" }
{ "timestamp": "2026-07-09T11:00:00Z", "left_thruster": 12.5, "right_thruster": 12.3 }
{ "timestamp": "2026-07-09T11:00:00Z", "acceleration": 1.2 }
{ "timestamp": "2026-07-09T11:00:00Z", "velocity": 2.5 }
```

---

## WebRTC Camera Streaming

The `webrtc_client` connects to the [Autonomous-Boat-Telemetry](https://github.com/AGH-Solar-Boat/Autonomous-Boat-Telemetry) signaling endpoint and establishes a peer-to-peer video channel with the React dashboard.

| Parameter | Value |
|-----------|-------|
| Signaling endpoint | `SIGNALING_SERVER` env var (`/ws/signaling`) |
| Peer role | `sender` |
| Data channel | `images` |
| Frame rate | ~30 fps (33 ms interval) |
| Image format | JPEG → base64 data URI |
| STUN servers | `stun.l.google.com:19302`, `stun1.l.google.com:19302` |
| Idle timeout | 30 s without frames → stop stream |

The signaling protocol is JSON over WebSocket:

```
sender → server:  { "event": "identify", "data": { "type": "sender" } }
server → sender:  { "event": "paired" }
sender → server:  { "event": "offer",         "data": { <SDP> } }
server → sender:  { "event": "answer",         "data": { <SDP> } }
           ↕       { "event": "ice-candidate",  "data": { <candidate> } }
```

---

## ROS 2 Custom Messages

**`ros_interfaces/msg/State`**

| Field | Type | Description |
|-------|------|-------------|
| `mission` | string | Current mission name |
| `state` | string | State machine state |
| `transition` | string | Last transition |

**`ros_interfaces/msg/Detection`**

| Field | Type | Description |
|-------|------|-------------|
| `detection_class` | uint8 | Category (buoy, dock, obstacle…) |
| `detection_type` | uint8 | Sub-type |
| `heading_diff` | float32 | Bearing difference (°) |
| `distance` | float32 | Range (m) |
| `x`, `y` | float32 | Local coordinates (m) |
| `area` | float32 | Bounding-box area (px²) |
| `bbox_*` | float32 | Bounding box corners |

---

## Connection to Autonomous-Boat-Telemetry

This repository is the **producer** side. For the full system to work, you need the companion platform running:

> **[Autonomous-Boat-Telemetry](https://github.com/AGH-Solar-Boat/Autonomous-Boat-Telemetry)** - FastAPI backend, TimescaleDB, and React dashboard that subscribe to the MQTT topics above and display live and historic telemetry.

Both sides must share the same:
- **MQTT broker** host and credentials
- **`TOPIC_HASH`** prefix (if any)
- **Signaling server URL** (`SIGNALING_SERVER` = backend's `/ws/signaling` endpoint)

---

## Maintainer

Przemysław Domagała - [przemyslaw.domagala@solarboat.agh.edu.pl](mailto:przemyslaw.domagala@solarboat.agh.edu.pl)  
AGH Solar Boat, Kraków
