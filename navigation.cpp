#include "navigation.h"
#include "sensors.h"
#include <EEPROM.h>
#include <math.h>

// ── Internal state ─────────────────────────────────────────

static Waypoint _waypoints[MAX_WAYPOINTS];
static uint8_t  _wpCount      = 0;
static uint8_t  _wpIndex      = 0;
static bool     _navigating   = false;
static bool     _complete     = false;

// Dead-reckoning position (metres relative to start)
static float _drX = 0.0f;
static float _drY = 0.0f;

// Fused position (lat/lng)
static double _curLat = 0.0;
static double _curLng = 0.0;

// Fused heading (degrees, 0 = north, CW)
static float _heading    = 0.0f;
static float _targetHdg  = 0.0f;
static float _targetSpd  = 0.0f;
static float _distToWp   = 0.0f;

// Previous encoder counts for delta
static long _prevL = 0;
static long _prevR = 0;

// Start position for DR (set on first GPS fix)
static bool   _originSet = false;
static double _originLat = 0.0;
static double _originLng = 0.0;

// ── Helpers ────────────────────────────────────────────────

static float degToRad(float d) { return d * (PI / 180.0f); }
static float radToDeg(float r) { return r * (180.0f / PI); }

// Normalise angle to [0, 360)
static float normAngle360(float a) {
    while (a < 0)    a += 360.0f;
    while (a >= 360) a -= 360.0f;
    return a;
}

// Normalise angle to [-180, 180)
static float normAngle180(float a) {
    while (a < -180) a += 360.0f;
    while (a >= 180) a -= 360.0f;
    return a;
}

// Haversine distance between two lat/lng in metres
static float haversineM(double lat1, double lng1, double lat2, double lng2) {
    double dLat = degToRad(lat2 - lat1);
    double dLng = degToRad(lng2 - lng1);
    double a = sin(dLat / 2.0) * sin(dLat / 2.0)
             + cos(degToRad(lat1)) * cos(degToRad(lat2))
             * sin(dLng / 2.0) * sin(dLng / 2.0);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    return (float)(6371000.0 * c);
}

// Bearing from (lat1,lng1) to (lat2,lng2), degrees 0-360
static float bearingDeg(double lat1, double lng1, double lat2, double lng2) {
    double dLng = degToRad(lng2 - lng1);
    double y = sin(dLng) * cos(degToRad(lat2));
    double x = cos(degToRad(lat1)) * sin(degToRad(lat2))
             - sin(degToRad(lat1)) * cos(degToRad(lat2)) * cos(dLng);
    return normAngle360(radToDeg(atan2(y, x)));
}

// Convert DR (x,y) metres from origin back to lat/lng
static void drToLatLng(double &lat, double &lng) {
    lat = _originLat + (_drY / 111320.0);
    lng = _originLng + (_drX / (111320.0 * cos(degToRad(_originLat))));
}

// ── EEPROM read / write ────────────────────────────────────

static void loadWaypoints() {
    _wpCount = EEPROM.read(EEPROM_WP_COUNT_ADDR);
    if (_wpCount > MAX_WAYPOINTS) _wpCount = 0;   // corrupt guard

    for (uint8_t i = 0; i < _wpCount; i++) {
        int addr = EEPROM_WP_DATA_ADDR + i * (int)sizeof(Waypoint);
        EEPROM.get(addr, _waypoints[i]);
    }
}

static void saveWaypointCount() {
    EEPROM.update(EEPROM_WP_COUNT_ADDR, _wpCount);
}

// ── Init ───────────────────────────────────────────────────

void Navigation::init() {
    loadWaypoints();
    _wpIndex    = 0;
    _navigating = false;
    _complete   = false;
    _drX = _drY = 0.0f;
    _heading    = 0.0f;
    _targetHdg  = 0.0f;
    _targetSpd  = 0.0f;
    _originSet  = false;

    const EncoderData &enc = Sensors::encoders();
    _prevL = enc.leftCounts;
    _prevR = enc.rightCounts;
}

// ── Per-tick update ────────────────────────────────────────

void Navigation::update() {

    const GpsData      &gps = Sensors::gps();
    const ImuData      &imu = Sensors::imu();
    const EncoderData  &enc = Sensors::encoders();

    // 1. Encoder deltas for dead reckoning
    long dL = enc.leftCounts  - _prevL;
    long dR = enc.rightCounts - _prevR;
    _prevL = enc.leftCounts;
    _prevR = enc.rightCounts;

    float distL = dL * METERS_PER_COUNT;
    float distR = dR * METERS_PER_COUNT;
    float distAvg   = (distL + distR) / 2.0f;
    float dTheta    = (distR - distL) / WHEEL_BASE_M;   // radians

    // 2. Fuse heading: complementary filter (gyro/encoder + GPS course)
    //    IMU gives cumulative yaw from gyro integration via MPU6050_light
    float imuHeading = normAngle360(-imu.yaw);  // negate if gyro Z is CCW-positive
    // Encoder-derived heading change
    float encHeadingDelta = radToDeg(dTheta);

    if (gps.valid && gps.speedMs > 0.5f) {
        // GPS course is reliable when moving
        _heading = normAngle360(
            COMPASS_ALPHA * normAngle360(_heading + encHeadingDelta)
            + (1.0f - COMPASS_ALPHA) * gps.courseDeg
        );
    } else {
        // Pure dead-reckoning heading
        _heading = normAngle360(_heading + encHeadingDelta);
    }

    // 3. Update dead-reckoning position
    float headRad = degToRad(_heading);
    _drX += distAvg * sin(headRad);   // east
    _drY += distAvg * cos(headRad);   // north

    // 4. Fuse position with GPS
    if (!_originSet && gps.valid) {
        _originLat = gps.lat;
        _originLng = gps.lng;
        _originSet = true;
        _drX = 0.0f;
        _drY = 0.0f;
    }

    if (_originSet) {
        drToLatLng(_curLat, _curLng);

        // When GPS is available, nudge DR toward GPS (simple correction)
        if (gps.valid && !Sensors::gpsLost()) {
            double gpsX = (gps.lng - _originLng) * 111320.0 * cos(degToRad(_originLat));
            double gpsY = (gps.lat - _originLat) * 111320.0;
            // Blend: 90 % DR, 10 % GPS each tick
            _drX = 0.90f * _drX + 0.10f * (float)gpsX;
            _drY = 0.90f * _drY + 0.10f * (float)gpsY;
        }
    }

    // 5. Waypoint navigation logic
    if (!_navigating || _complete) {
        _targetSpd = 0.0f;
        return;
    }

    Waypoint &wp = _waypoints[_wpIndex];
    _distToWp  = haversineM(_curLat, _curLng, wp.lat, wp.lng);
    _targetHdg = bearingDeg(_curLat, _curLng, wp.lat, wp.lng);

    // Arrived?
    if (_distToWp < WAYPOINT_RADIUS_M) {
        _wpIndex++;
        if (_wpIndex >= _wpCount) {
            _complete   = true;
            _navigating = false;
            _targetSpd  = 0.0f;
            return;
        }
    }

    // Slow down near waypoint
    if (_distToWp < WAYPOINT_RADIUS_M * 2.0f) {
        _targetSpd = CRUISE_SPEED_MS * 0.5f;
    } else {
        _targetSpd = CRUISE_SPEED_MS;
    }
}

// ── Waypoint management ────────────────────────────────────

uint8_t Navigation::waypointCount()         { return _wpCount; }
uint8_t Navigation::currentWaypointIndex()  { return _wpIndex; }

bool Navigation::addWaypoint(float lat, float lng) {
    if (_wpCount >= MAX_WAYPOINTS) return false;
    _waypoints[_wpCount].lat = lat;
    _waypoints[_wpCount].lng = lng;

    int addr = EEPROM_WP_DATA_ADDR + _wpCount * (int)sizeof(Waypoint);
    EEPROM.put(addr, _waypoints[_wpCount]);
    _wpCount++;
    saveWaypointCount();
    return true;
}

void Navigation::clearWaypoints() {
    _wpCount = 0;
    _wpIndex = 0;
    saveWaypointCount();
    _navigating = false;
    _complete   = false;
}

Waypoint Navigation::getWaypoint(uint8_t i) {
    if (i < _wpCount) return _waypoints[i];
    Waypoint empty = {0, 0};
    return empty;
}

// ── Outputs ────────────────────────────────────────────────

float  Navigation::getTargetHeading()  { return _targetHdg; }
float  Navigation::getTargetSpeed()    { return _targetSpd; }
float  Navigation::getCurrentHeading() { return _heading; }

double Navigation::getCurrentLat()     { return _curLat; }
double Navigation::getCurrentLng()     { return _curLng; }
float  Navigation::distanceToWaypoint(){ return _distToWp; }

bool Navigation::isNavigating()        { return _navigating && !_complete; }
bool Navigation::isComplete()          { return _complete; }

void Navigation::startNavigation() {
    if (_wpCount > 0) {
        _wpIndex    = 0;
        _navigating = true;
        _complete   = false;
    }
}

void Navigation::stopNavigation() {
    _navigating = false;
    _targetSpd  = 0.0f;
}
