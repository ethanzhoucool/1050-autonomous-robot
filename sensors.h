#ifndef SENSORS_H
#define SENSORS_H

#include "config.h"

// ── Data structures ────────────────────────────────────────

struct GpsData {
    double lat;
    double lng;
    float  speedMs;          // ground speed in m/s
    float  courseDeg;        // course over ground, degrees
    bool   valid;            // fix quality OK
    uint32_t lastFixMs;      // millis() of last valid fix
};

struct ImuData {
    float yaw;               // integrated Z-axis angle, degrees
    float pitch;
    float roll;
    float gyroZ;             // raw gyro Z rate, deg/s
    bool  valid;
};

struct EncoderData {
    long  leftCounts;
    long  rightCounts;
    float leftSpeed;         // m/s (computed each update)
    float rightSpeed;
};

struct UltrasonicData {
    float front;             // distance in metres (0 if invalid)
    float left;
    float right;
    bool  frontValid;
    bool  leftValid;
    bool  rightValid;
};

struct LidarPoint {
    float angle;             // 0-360 degrees
    float distance;          // metres
    uint8_t quality;
    bool  valid;
};

// ── Public API ─────────────────────────────────────────────

namespace Sensors {

    void init();
    void update();           // call once per main-loop tick

    const GpsData&        gps();
    const ImuData&        imu();
    const EncoderData&    encoders();
    const UltrasonicData& ultrasonics();

    // LiDAR ring buffer – latest full scan
    uint16_t       lidarPointCount();
    const LidarPoint& lidarPoint(uint16_t index);
    bool           lidarHealthy();

    // Fault helpers
    bool gpsLost();          // no fix for > GPS_TIMEOUT_MS
    bool imuFault();

    // Encoder helpers
    void resetEncoders();
}

#endif // SENSORS_H
