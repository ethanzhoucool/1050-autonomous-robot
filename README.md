# 1050 Autonomous Robot Controller

Autonomous GPS waypoint-following robot with LiDAR and ultrasonic obstacle avoidance, built on Arduino Mega 2560 R3.

## Architecture

```
main.ino          Entry point, 50 Hz control loop
 ├── sensors       GPS, IMU, encoders, ultrasonics, RPLidar
 ├── obstacle      Polar obstacle grid, threat classification, VFH avoidance
 ├── navigation    Waypoint following, dead reckoning, sensor fusion
 └── motors        PID speed control, differential steering, e-stop
```

## Hardware

- **MCU:** Arduino Mega 2560 R3
- **GPS:** Serial1 (9600 baud)
- **IMU:** MPU-6050 (I2C)
- **LiDAR:** RPLidar (Serial3, 115200 baud)
- **Motors:** L298N dual H-bridge with quadrature encoders
- **Ultrasonics:** 3x HC-SR04 (front, left, right)

## Required Libraries

Install via Arduino Library Manager:

- TinyGPSPlus
- MPU6050_light
- Encoder
- PID_v1
- RPLidar

## Serial Commands

Connect via USB serial at 115200 baud:

Latitude and longitude are decimal degrees (e.g. `WP 43.4723 -80.5449`).

| Command | Description |
|---|---|
| `WP <lat> <lng>` | Add a waypoint (up to 50, stored in EEPROM) |
| `WP CLEAR` | Erase all waypoints |
| `GO` | Start navigation |
| `STOP` | Stop navigation |
| `RESUME` | Clear emergency stop |
| `STATUS` | Print telemetry |

## Obstacle Threat Levels

| Level | Distance | Action |
|---|---|---|
| Green | > 5 m | Full speed |
| Yellow | 2 - 5 m | Reduce speed |
| Red | 0.5 - 2 m | Avoidance manoeuvre |
| Critical | < 0.5 m | Emergency stop |

## Configuration

Pin assignments and tuning parameters are in `config.h`. Key values to adjust for your hardware:

- `ENCODER_CPR` - encoder counts per wheel revolution
- `WHEEL_DIAMETER_M` / `WHEEL_BASE_M` - chassis dimensions
- `PID_KP` / `PID_KI` / `PID_KD` - motor PID gains
- `TURN_KP` - steering responsiveness
