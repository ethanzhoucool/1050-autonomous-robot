#include "obstacle.h"
#include "sensors.h"

// ── Internal state ─────────────────────────────────────────

static float       _sectorDist[GRID_SECTORS];    // min distance per sector
static uint32_t    _sectorStamp[GRID_SECTORS];    // millis() of last update
static ThreatLevel _sectorThreat[GRID_SECTORS];

static ThreatLevel _overallThreat   = THREAT_CLEAR;
static float       _speedFactor     = 1.0f;
static float       _avoidHeading    = 0.0f;
static bool        _hasPath         = true;

// ── Helpers ────────────────────────────────────────────────

static ThreatLevel classifyDistance(float d) {
    if (d < DIST_CRITICAL) return THREAT_CRITICAL;
    if (d < DIST_RED)      return THREAT_RED;
    if (d < DIST_YELLOW)   return THREAT_YELLOW;
    return THREAT_CLEAR;
}

static uint8_t angleToSector(float angleDeg) {
    // Sector 0 = 0°..9.99°, sector 1 = 10°..19.99°, etc.
    int s = (int)(angleDeg / (360.0f / GRID_SECTORS));
    if (s < 0) s += GRID_SECTORS;
    if (s >= GRID_SECTORS) s -= GRID_SECTORS;
    return (uint8_t)s;
}

static float sectorToAngle(uint8_t sector) {
    return sector * (360.0f / GRID_SECTORS) + (180.0f / GRID_SECTORS);
}

// Normalise angle to [0, 360)
static float normAngle(float a) {
    while (a < 0)    a += 360.0f;
    while (a >= 360) a -= 360.0f;
    return a;
}

// ── Init ───────────────────────────────────────────────────

void Obstacle::init() {
    for (uint8_t i = 0; i < GRID_SECTORS; i++) {
        _sectorDist[i]   = GRID_MAX_RANGE;
        _sectorStamp[i]  = 0;
        _sectorThreat[i] = THREAT_CLEAR;
    }
    _overallThreat = THREAT_CLEAR;
    _speedFactor   = 1.0f;
    _avoidHeading  = 0.0f;
    _hasPath       = true;
}

// ── Main update (~5 Hz effective due to LiDAR scan rate) ───

void Obstacle::update() {
    uint32_t now = millis();

    // 1. Decay stale sectors
    for (uint8_t i = 0; i < GRID_SECTORS; i++) {
        if (now - _sectorStamp[i] > GRID_DECAY_MS) {
            _sectorDist[i]  = GRID_MAX_RANGE;
            _sectorThreat[i] = THREAT_CLEAR;
        }
    }

    // 2. Ingest LiDAR points into polar grid
    uint16_t n = Sensors::lidarPointCount();
    for (uint16_t i = 0; i < n; i++) {
        const LidarPoint &pt = Sensors::lidarPoint(i);
        if (!pt.valid || pt.distance > GRID_MAX_RANGE) continue;

        uint8_t s = angleToSector(pt.angle);
        if (pt.distance < _sectorDist[s]) {       // keep closest
            _sectorDist[s]  = pt.distance;
            _sectorStamp[s] = now;
        }
    }

    // 3. Ingest ultrasonic readings (map to fixed sectors)
    const UltrasonicData &us = Sensors::ultrasonics();
    if (us.frontValid && us.front < _sectorDist[0]) {
        _sectorDist[0]  = us.front;                // sector 0 ≈ dead ahead
        _sectorStamp[0] = now;
    }
    // Left ultrasonic → sector 27 (≈ 270°, i.e. left)
    uint8_t sLeft = angleToSector(270.0f);
    if (us.leftValid && us.left < _sectorDist[sLeft]) {
        _sectorDist[sLeft]  = us.left;
        _sectorStamp[sLeft] = now;
    }
    // Right ultrasonic → sector 9 (≈ 90°, i.e. right)
    uint8_t sRight = angleToSector(90.0f);
    if (us.rightValid && us.right < _sectorDist[sRight]) {
        _sectorDist[sRight]  = us.right;
        _sectorStamp[sRight] = now;
    }

    // 4. Classify each sector
    for (uint8_t i = 0; i < GRID_SECTORS; i++) {
        _sectorThreat[i] = classifyDistance(_sectorDist[i]);
    }

    // 5. Determine overall threat in forward arc (±45°, sectors 0-4 & 32-35)
    _overallThreat = THREAT_CLEAR;
    for (uint8_t i = 0; i < GRID_SECTORS; i++) {
        float ang = sectorToAngle(i);
        // Forward arc: 0°±45° → [315°..360°) ∪ [0°..45°]
        bool inFront = (ang <= 45.0f) || (ang >= 315.0f);
        if (inFront && _sectorThreat[i] > _overallThreat) {
            _overallThreat = _sectorThreat[i];
        }
    }

    // 6. Speed factor
    switch (_overallThreat) {
        case THREAT_CLEAR:    _speedFactor = 1.0f;  break;
        case THREAT_YELLOW:   _speedFactor = 0.5f;  break;
        case THREAT_RED:      _speedFactor = 0.25f; break;
        case THREAT_CRITICAL: _speedFactor = 0.0f;  break;
    }

    // 7. Compute avoidance heading (simple VFH gap-finder)
    //    Find the widest consecutive "clear" gap and aim for its centre.
    if (_overallThreat >= THREAT_RED) {
        int bestStart = -1, bestLen = 0;
        int curStart  = -1, curLen  = 0;

        for (int pass = 0; pass < GRID_SECTORS * 2; pass++) {
            uint8_t s = pass % GRID_SECTORS;
            if (_sectorDist[s] >= DIST_RED) {
                if (curStart < 0) curStart = pass;
                curLen++;
                if (curLen > bestLen) {
                    bestLen  = curLen;
                    bestStart = curStart;
                }
            } else {
                curStart = -1;
                curLen   = 0;
            }
        }

        if (bestLen > 0) {
            int mid = bestStart + bestLen / 2;
            _avoidHeading = normAngle(sectorToAngle(mid % GRID_SECTORS));
            _hasPath = true;
        } else {
            _hasPath = false;   // boxed in – let main loop e-stop
        }
    } else {
        _hasPath = true;
    }
}

// ── Accessors ──────────────────────────────────────────────

ThreatLevel Obstacle::getThreatLevel()      { return _overallThreat; }
float       Obstacle::getSpeedFactor()      { return _speedFactor; }
float       Obstacle::getAvoidanceHeading() { return _avoidHeading; }
bool        Obstacle::hasAvoidancePath()    { return _hasPath; }

float       Obstacle::sectorDistance(uint8_t s) { return _sectorDist[s % GRID_SECTORS]; }
ThreatLevel Obstacle::sectorThreat(uint8_t s)   { return _sectorThreat[s % GRID_SECTORS]; }
