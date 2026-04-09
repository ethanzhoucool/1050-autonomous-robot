// ================================================================
//  main.ino  –  Autonomous Robot Controller
//  Target: Arduino Mega 2560 R3
//  Loop:   50 Hz fixed-rate
//
//  Libraries required (install via Arduino Library Manager):
//    - TinyGPSPlus          (GPS parsing)
//    - MPU6050_light         (IMU)
//    - Encoder               (quadrature decoder)
//    - PID_v1                (motor PID)
//    - RPLidar               (Slamtec LiDAR driver)
// ================================================================

#include "config.h"
#include "sensors.h"
#include "obstacle.h"
#include "navigation.h"
#include "motors.h"

// ── Timing ─────────────────────────────────────────────────
static uint32_t _lastLoopUs  = 0;
static uint32_t _loopCount   = 0;

// ── Status LED patterns ────────────────────────────────────
static uint32_t _lastLedMs   = 0;
static bool     _ledState    = false;

static void updateStatusLED(ThreatLevel threat) {
    uint32_t now = millis();
    uint16_t interval;

    switch (threat) {
        case THREAT_CLEAR:    interval = 1000; break;   // slow blink
        case THREAT_YELLOW:   interval = 500;  break;   // medium blink
        case THREAT_RED:      interval = 150;  break;   // fast blink
        case THREAT_CRITICAL: interval = 50;   break;   // strobe
        default:              interval = 1000; break;
    }

    if (now - _lastLedMs >= interval) {
        _lastLedMs = now;
        _ledState  = !_ledState;
        digitalWrite(LED_STATUS, _ledState ? HIGH : LOW);
    }
}

// ── Serial command parser (minimal) ────────────────────────
//  Commands over USB serial:
//    WP <lat> <lng>   – add waypoint
//    WP CLEAR         – clear all waypoints
//    GO               – start navigation
//    STOP             – stop navigation
//    STATUS           – print telemetry
//    RESUME           – clear e-stop

static void handleSerial() {
    if (!DEBUG_SERIAL.available()) return;

    String line = DEBUG_SERIAL.readStringUntil('\n');
    line.trim();

    if (line.startsWith("WP CLEAR")) {
        Navigation::clearWaypoints();
        DEBUG_SERIAL.println(F("[CMD] Waypoints cleared."));

    } else if (line.startsWith("WP ")) {
        // Parse "WP <lat> <lng>"
        int spaceIdx = line.indexOf(' ', 3);
        if (spaceIdx > 0) {
            float lat = line.substring(3, spaceIdx).toFloat();
            float lng = line.substring(spaceIdx + 1).toFloat();
            if (Navigation::addWaypoint(lat, lng)) {
                DEBUG_SERIAL.print(F("[CMD] WP added #"));
                DEBUG_SERIAL.print(Navigation::waypointCount());
                DEBUG_SERIAL.print(F(": "));
                DEBUG_SERIAL.print(lat, 6);
                DEBUG_SERIAL.print(F(", "));
                DEBUG_SERIAL.println(lng, 6);
            } else {
                DEBUG_SERIAL.println(F("[CMD] WP list full!"));
            }
        }

    } else if (line == "GO") {
        Navigation::startNavigation();
        DEBUG_SERIAL.println(F("[CMD] Navigation started."));

    } else if (line == "STOP") {
        Navigation::stopNavigation();
        Motors::setTargetSpeeds(0, 0);
        Motors::update();
        DEBUG_SERIAL.println(F("[CMD] Stopped."));

    } else if (line == "RESUME") {
        Motors::resume();
        DEBUG_SERIAL.println(F("[CMD] E-stop cleared."));

    } else if (line == "STATUS") {
        DEBUG_SERIAL.print(F("Heading: "));   DEBUG_SERIAL.print(Navigation::getCurrentHeading(), 1);
        DEBUG_SERIAL.print(F("  GPS: "));     DEBUG_SERIAL.print(Sensors::gps().valid ? "FIX" : "---");
        DEBUG_SERIAL.print(F("  Threat: "));  DEBUG_SERIAL.print(Obstacle::getThreatLevel());
        DEBUG_SERIAL.print(F("  WP: "));      DEBUG_SERIAL.print(Navigation::currentWaypointIndex());
        DEBUG_SERIAL.print(F("/"));            DEBUG_SERIAL.print(Navigation::waypointCount());
        DEBUG_SERIAL.print(F("  Dist: "));    DEBUG_SERIAL.print(Navigation::distanceToWaypoint(), 1);
        DEBUG_SERIAL.print(F("m  SPD L/R: "));
        DEBUG_SERIAL.print(Sensors::encoders().leftSpeed, 2);
        DEBUG_SERIAL.print(F("/"));
        DEBUG_SERIAL.println(Sensors::encoders().rightSpeed, 2);
    }
}

// ── Setup ──────────────────────────────────────────────────

void setup() {
    DEBUG_SERIAL.begin(DEBUG_BAUD);
    DEBUG_SERIAL.println(F("=== Robot Init ==="));

    pinMode(LED_STATUS, OUTPUT);
    digitalWrite(LED_STATUS, HIGH);        // LED on during init

    Sensors::init();
    Obstacle::init();
    Navigation::init();
    Motors::init();

    DEBUG_SERIAL.print(F("Waypoints in EEPROM: "));
    DEBUG_SERIAL.println(Navigation::waypointCount());
    DEBUG_SERIAL.println(F("Commands: WP <lat> <lng> | WP CLEAR | GO | STOP | RESUME | STATUS"));
    DEBUG_SERIAL.println(F("=== Ready (50 Hz loop) ==="));

    digitalWrite(LED_STATUS, LOW);
    _lastLoopUs = micros();
}

// ── Main control loop (50 Hz) ──────────────────────────────

void loop() {

    // ---- Fixed-rate gate -----------------------------------
    uint32_t now = micros();
    if (now - _lastLoopUs < LOOP_PERIOD_US) {
        // Between ticks: handle serial commands
        handleSerial();
        return;
    }
    _lastLoopUs = now;
    _loopCount++;

    // ---- 1. Sensor update ----------------------------------
    Sensors::update();

    // ---- 2. Obstacle detection -----------------------------
    Obstacle::update();

    // ---- 3. Emergency-stop check ---------------------------
    ThreatLevel threat = Obstacle::getThreatLevel();

    if (threat == THREAT_CRITICAL || !Obstacle::hasAvoidancePath()) {
        if (!Motors::isEmergencyStopped()) {
            Motors::emergencyStop();
            DEBUG_SERIAL.println(F("[!] E-STOP: critical obstacle"));
        }
        updateStatusLED(THREAT_CRITICAL);
        return;    // skip everything else until cleared
    }

    // Auto-resume once threat drops below CRITICAL
    if (Motors::isEmergencyStopped()) {
        Motors::resume();
        DEBUG_SERIAL.println(F("[*] E-stop cleared – resuming"));
    }

    // ---- 4. Navigation update ------------------------------
    Navigation::update();

    // ---- 5. Compute motor commands -------------------------
    float targetSpeed   = Navigation::getTargetSpeed();
    float targetHeading = Navigation::getTargetHeading();
    float currentHeading = Navigation::getCurrentHeading();

    // Apply obstacle avoidance heading when RED
    if (threat >= THREAT_RED) {
        targetHeading = Obstacle::getAvoidanceHeading();
    }

    // Apply obstacle speed factor
    targetSpeed *= Obstacle::getSpeedFactor();

    // Heading error → differential steering
    float headingError = targetHeading - currentHeading;
    // Normalise to [-180, 180]
    while (headingError >  180.0f) headingError -= 360.0f;
    while (headingError < -180.0f) headingError += 360.0f;

    float turnRate  = headingError * TURN_KP;
    float leftSpd   = targetSpeed - turnRate;
    float rightSpd  = targetSpeed + turnRate;

    // Clamp to speed limit
    leftSpd  = constrain(leftSpd,  -MAX_SPEED_MS, MAX_SPEED_MS);
    rightSpd = constrain(rightSpd, -MAX_SPEED_MS, MAX_SPEED_MS);

    // ---- 6. Drive motors -----------------------------------
    Motors::setTargetSpeeds(leftSpd, rightSpd);
    Motors::update();

    // ---- 7. Status LED -------------------------------------
    updateStatusLED(threat);

    // ---- 8. Periodic telemetry (1 Hz) ----------------------
    if (_loopCount % LOOP_HZ == 0) {
        DEBUG_SERIAL.print(F("H:"));   DEBUG_SERIAL.print(currentHeading, 0);
        DEBUG_SERIAL.print(F(" T:"));  DEBUG_SERIAL.print(threat);
        DEBUG_SERIAL.print(F(" WP:")); DEBUG_SERIAL.print(Navigation::currentWaypointIndex());
        DEBUG_SERIAL.print(F("/"));    DEBUG_SERIAL.print(Navigation::waypointCount());
        DEBUG_SERIAL.print(F(" D:")); DEBUG_SERIAL.print(Navigation::distanceToWaypoint(), 1);
        DEBUG_SERIAL.print(F("m PWM:"));
        DEBUG_SERIAL.print((int)Motors::getLeftPWM());
        DEBUG_SERIAL.print(F("/"));
        DEBUG_SERIAL.println((int)Motors::getRightPWM());
    }
}
