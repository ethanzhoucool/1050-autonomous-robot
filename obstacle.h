#ifndef OBSTACLE_H
#define OBSTACLE_H

#include "config.h"

// Threat-level enum (ordered by severity)
enum ThreatLevel : uint8_t {
    THREAT_CLEAR    = 0,   // > 5 m   – full speed
    THREAT_YELLOW   = 1,   // 2-5 m   – reduce speed
    THREAT_RED      = 2,   // 0.5-2 m – avoidance
    THREAT_CRITICAL = 3    // < 0.5 m – e-stop
};

namespace Obstacle {

    void init();
    void update();                      // call after Sensors::update()

    ThreatLevel getThreatLevel();       // worst threat in forward arc
    float       getSpeedFactor();       // 1.0 clear → 0.0 critical
    float       getAvoidanceHeading();  // suggested heading (degrees) when RED
    bool        hasAvoidancePath();     // false if boxed in on all sides

    // Per-sector query (0 = dead-ahead, CW)
    float       sectorDistance(uint8_t sector);
    ThreatLevel sectorThreat(uint8_t sector);
}

#endif // OBSTACLE_H
