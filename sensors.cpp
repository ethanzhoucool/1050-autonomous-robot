#include "sensors.h"

#include <Wire.h>
#include <TinyGPSPlus.h>
#include <MPU6050_light.h>
#include <Encoder.h>
#include <RPLidar.h>

// ── Internal objects ───────────────────────────────────────

static TinyGPSPlus  _tinyGps;
static MPU6050       _mpu(Wire);
static Encoder       _encLeft(ENC_LEFT_A, ENC_LEFT_B);
static Encoder       _encRight(ENC_RIGHT_A, ENC_RIGHT_B);
static RPLidar       _lidar;

// ── State ──────────────────────────────────────────────────

static GpsData        _gps;
static ImuData        _imu;
static EncoderData    _enc;
static UltrasonicData _us;

// LiDAR scan buffer (single revolution)
#define LIDAR_BUF_SIZE 360
static LidarPoint     _lidarBuf[LIDAR_BUF_SIZE];
static uint16_t       _lidarCount = 0;
static bool           _lidarOk    = false;

// Timing helpers
static uint32_t _lastEncTime   = 0;
static long     _prevLeftCnt   = 0;
static long     _prevRightCnt  = 0;
static uint32_t _lastUsTime    = 0;

// ── Ultrasonic helper (blocking, but < 30 ms) ─────────────

static float readUltrasonic(uint8_t trigPin, uint8_t echoPin, bool &ok) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    unsigned long dur = pulseIn(echoPin, HIGH, US_TIMEOUT_US);
    if (dur == 0) {
        ok = false;
        return 0.0f;
    }
    ok = true;
    return (dur * 0.000343f) / 2.0f;   // speed of sound / 2
}

// ── Init ───────────────────────────────────────────────────

void Sensors::init() {
    // GPS
    GPS_SERIAL.begin(GPS_BAUD);
    _gps = {};

    // IMU
    Wire.begin();
    byte imuStatus = _mpu.begin();
    _imu.valid = (imuStatus == 0);
    if (_imu.valid) {
        DEBUG_SERIAL.println(F("[IMU] Calibrating – keep robot still..."));
        _mpu.calcOffsets();
        DEBUG_SERIAL.println(F("[IMU] Done."));
    } else {
        DEBUG_SERIAL.println(F("[IMU] INIT FAILED"));
    }

    // Encoders
    _encLeft.write(0);
    _encRight.write(0);
    _enc = {};
    _prevLeftCnt  = 0;
    _prevRightCnt = 0;
    _lastEncTime  = micros();

    // Ultrasonics
    pinMode(US_FRONT_TRIG, OUTPUT);  pinMode(US_FRONT_ECHO, INPUT);
    pinMode(US_LEFT_TRIG,  OUTPUT);  pinMode(US_LEFT_ECHO,  INPUT);
    pinMode(US_RIGHT_TRIG, OUTPUT);  pinMode(US_RIGHT_ECHO, INPUT);
    _us = {};

    // LiDAR
    LIDAR_SERIAL.begin(LIDAR_BAUD);
    _lidar.begin(LIDAR_SERIAL);
    pinMode(LIDAR_MOTOR_PIN, OUTPUT);
    analogWrite(LIDAR_MOTOR_PIN, 255);   // spin up motor
    _lidarCount = 0;

    _lastUsTime = millis();
}

// ── Per-tick update ────────────────────────────────────────

void Sensors::update() {

    // ---- GPS -----------------------------------------------
    while (GPS_SERIAL.available()) {
        _tinyGps.encode(GPS_SERIAL.read());
    }
    if (_tinyGps.location.isUpdated()) {
        _gps.lat       = _tinyGps.location.lat();
        _gps.lng       = _tinyGps.location.lng();
        _gps.speedMs   = _tinyGps.speed.mps();
        _gps.courseDeg = _tinyGps.course.deg();
        _gps.valid     = _tinyGps.location.isValid();
        _gps.lastFixMs = millis();
    }

    // ---- IMU -----------------------------------------------
    if (_imu.valid) {
        _mpu.update();
        _imu.yaw   = _mpu.getAngleZ();      // cumulative angle
        _imu.pitch = _mpu.getAngleX();
        _imu.roll  = _mpu.getAngleY();
        _imu.gyroZ = _mpu.getGyroZ();        // deg/s
    }

    // ---- Encoders ------------------------------------------
    long nowL = _encLeft.read();
    long nowR = _encRight.read();
    uint32_t nowUs = micros();
    float dt = (nowUs - _lastEncTime) * 1e-6f;

    if (dt > 0.0f) {
        long dL = nowL - _prevLeftCnt;
        long dR = nowR - _prevRightCnt;
        _enc.leftCounts  = nowL;
        _enc.rightCounts = nowR;
        _enc.leftSpeed   = (dL * METERS_PER_COUNT) / dt;
        _enc.rightSpeed  = (dR * METERS_PER_COUNT) / dt;
    }
    _prevLeftCnt  = nowL;
    _prevRightCnt = nowR;
    _lastEncTime  = nowUs;

    // ---- Ultrasonics (stagger: one sensor per cycle) -------
    //  At 50 Hz, each sensor is read ~17 Hz – well above 5 Hz
    static uint8_t usRound = 0;
    switch (usRound % 3) {
        case 0: _us.front = readUltrasonic(US_FRONT_TRIG, US_FRONT_ECHO, _us.frontValid); break;
        case 1: _us.left  = readUltrasonic(US_LEFT_TRIG,  US_LEFT_ECHO,  _us.leftValid);  break;
        case 2: _us.right = readUltrasonic(US_RIGHT_TRIG, US_RIGHT_ECHO, _us.rightValid); break;
    }
    usRound++;

    // ---- LiDAR ---------------------------------------------
    if (IS_OK(_lidar.waitPoint(0))) {            // non-blocking (timeout=0)
        RPLidarMeasurement pt = _lidar.getCurrentPoint();
        if (pt.quality > 0 && pt.distance > 0) {
            uint16_t idx = _lidarCount < LIDAR_BUF_SIZE ? _lidarCount : (uint16_t)(pt.angle);  // wrap
            if (pt.startBit) {
                _lidarCount = 0;                 // new revolution
            }
            if (_lidarCount < LIDAR_BUF_SIZE) {
                _lidarBuf[_lidarCount].angle    = pt.angle;
                _lidarBuf[_lidarCount].distance = pt.distance / 1000.0f;  // mm → m
                _lidarBuf[_lidarCount].quality  = pt.quality;
                _lidarBuf[_lidarCount].valid    = true;
                _lidarCount++;
            }
        }
        _lidarOk = true;
    } else {
        // Try to restart scanning if idle
        static uint32_t lastRetry = 0;
        if (millis() - lastRetry > 1000) {
            rplidar_response_device_info_t info;
            if (IS_OK(_lidar.getDeviceInfo(info, 100))) {
                _lidar.startScan();
            }
            lastRetry = millis();
        }
    }
}

// ── Accessors ──────────────────────────────────────────────

const GpsData&        Sensors::gps()         { return _gps; }
const ImuData&        Sensors::imu()         { return _imu; }
const EncoderData&    Sensors::encoders()    { return _enc; }
const UltrasonicData& Sensors::ultrasonics() { return _us; }

uint16_t Sensors::lidarPointCount()               { return _lidarCount; }
const LidarPoint& Sensors::lidarPoint(uint16_t i) { return _lidarBuf[i]; }
bool Sensors::lidarHealthy()                       { return _lidarOk; }

bool Sensors::gpsLost() {
    return (millis() - _gps.lastFixMs) > GPS_TIMEOUT_MS;
}

bool Sensors::imuFault() {
    return !_imu.valid;
}

void Sensors::resetEncoders() {
    _encLeft.write(0);
    _encRight.write(0);
    _enc.leftCounts  = 0;
    _enc.rightCounts = 0;
    _prevLeftCnt     = 0;
    _prevRightCnt    = 0;
}
