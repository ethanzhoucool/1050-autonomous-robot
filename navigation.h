#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "config.h"

struct Waypoint {
    float lat;
    float lng;
};

namespace Navigation {

    void init();
    void update();                      // call after Obstacle::update()

    // ── Waypoint management (EEPROM-backed) ────────────────
    uint8_t  waypointCount();
    bool     addWaypoint(float lat, float lng);
    void     clearWaypoints();
    Waypoint getWaypoint(uint8_t index);
    uint8_t  currentWaypointIndex();

    // ── Outputs for motor control ──────────────────────────
    float getTargetHeading();           // degrees, 0-360 (compass)
    float getTargetSpeed();             // m/s (before obstacle factor)
    float getCurrentHeading();          // fused heading, degrees 0-360

    // ── Position ───────────────────────────────────────────
    double getCurrentLat();
    double getCurrentLng();
    float  distanceToWaypoint();        // metres to current WP

    // ── Status ─────────────────────────────────────────────
    bool isNavigating();                // waypoints loaded & not finished
    bool isComplete();                  // all waypoints reached
    void startNavigation();             // begin from WP 0
    void stopNavigation();
}

#endif // NAVIGATION_H
