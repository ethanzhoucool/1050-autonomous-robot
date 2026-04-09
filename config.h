#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================
//  SERIAL PORTS  (Arduino Mega 2560)
// ============================================================
#define DEBUG_SERIAL    Serial    // USB – serial monitor
#define DEBUG_BAUD      115200

#define GPS_SERIAL      Serial1   // pins 19 RX / 18 TX
#define GPS_BAUD        9600

#define LIDAR_SERIAL    Serial3   // pins 15 RX / 14 TX
#define LIDAR_BAUD      115200

// ============================================================
//  I2C  –  MPU-6050 on default SDA 20 / SCL 21
// ============================================================

// ============================================================
//  ENCODER PINS  (one interrupt pin per encoder for good perf)
// ============================================================
#define ENC_LEFT_A      2    // INT4
#define ENC_LEFT_B      4
#define ENC_RIGHT_A     3    // INT5
#define ENC_RIGHT_B     5

// ============================================================
//  MOTOR DRIVER PINS  (L298N dual H-bridge)
// ============================================================
#define MOTOR_LEFT_EN   6    // PWM
#define MOTOR_LEFT_IN1  7
#define MOTOR_LEFT_IN2  8
#define MOTOR_RIGHT_EN  9    // PWM
#define MOTOR_RIGHT_IN1 10
#define MOTOR_RIGHT_IN2 11
#define MOTOR_DRIVER_EN 12   // HIGH = driver enabled

// ============================================================
//  ULTRASONIC PINS  (HC-SR04)
// ============================================================
#define US_FRONT_TRIG   22
#define US_FRONT_ECHO   23
#define US_LEFT_TRIG    24
#define US_LEFT_ECHO    25
#define US_RIGHT_TRIG   26
#define US_RIGHT_ECHO   27

// ============================================================
//  RPLidar MOTOR control pin (PWM to spin the LiDAR head)
// ============================================================
#define LIDAR_MOTOR_PIN 44   // PWM-capable

// ============================================================
//  STATUS LED
// ============================================================
#define LED_STATUS      13

// ============================================================
//  PHYSICAL CONSTANTS
// ============================================================
#define WHEEL_DIAMETER_M    0.065f       // 65 mm wheels
#define WHEEL_BASE_M        0.20f        // 200 mm track width
#define ENCODER_CPR         1440L        // counts per wheel revolution
#define WHEEL_CIRCUMFERENCE (float)(WHEEL_DIAMETER_M * PI)
#define METERS_PER_COUNT    (WHEEL_CIRCUMFERENCE / (float)ENCODER_CPR)

// ============================================================
//  SPEED LIMITS
// ============================================================
#define MAX_SPEED_MS        1.25f        // 4.5 km/h
#define CRUISE_SPEED_MS     0.80f        // default cruising speed

// ============================================================
//  NAVIGATION
// ============================================================
#define MAX_WAYPOINTS       50
#define WAYPOINT_RADIUS_M   2.0f         // "arrived" threshold
#define COMPASS_ALPHA       0.98f        // complementary filter weight (IMU)

// ============================================================
//  OBSTACLE THRESHOLDS  (metres)
//    Green    > 5 m        – clear
//    Yellow   2 – 5 m      – reduce speed
//    Red      0.5 – 2 m    – avoidance manoeuvre
//    Critical < 0.5 m      – emergency stop
// ============================================================
#define DIST_CRITICAL       0.5f
#define DIST_RED            2.0f
#define DIST_YELLOW         5.0f

// ============================================================
//  POLAR OBSTACLE GRID
// ============================================================
#define GRID_SECTORS        36           // 10° per sector
#define GRID_MAX_RANGE      6.0f         // ignore readings beyond this
#define GRID_DECAY_MS       400          // clear stale data after this

// ============================================================
//  CONTROL LOOP
// ============================================================
#define LOOP_HZ             50
#define LOOP_PERIOD_US      (1000000UL / LOOP_HZ)

// ============================================================
//  PID TUNING  (per-motor speed PID)
// ============================================================
#define PID_KP              2.0
#define PID_KI              5.0
#define PID_KD              0.1
#define PID_OUTPUT_MIN      0.0
#define PID_OUTPUT_MAX      255.0

// ============================================================
//  STEERING  (heading-error → differential gain)
// ============================================================
#define TURN_KP             0.01f        // rad/s per degree error

// ============================================================
//  FAULT DETECTION
// ============================================================
#define GPS_TIMEOUT_MS      3000
#define US_TIMEOUT_US       30000UL      // ~5 m max range

// ============================================================
//  EEPROM LAYOUT  (waypoints)
//    Byte 0      : uint8_t  waypointCount
//    Bytes 1..N  : float lat, float lng  (8 bytes each)
// ============================================================
#define EEPROM_WP_COUNT_ADDR  0
#define EEPROM_WP_DATA_ADDR   1

#endif // CONFIG_H
