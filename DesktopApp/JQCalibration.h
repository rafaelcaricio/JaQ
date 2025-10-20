#ifndef JQ_CALIBRATION_H
#define JQ_CALIBRATION_H

#include "JQMisc.h"
#include "JQServo.h"
#include <string>

struct ServoCalibration {
    int32_t trimOffset;
    int32_t trimDirection;
    int32_t minLimit;
    int32_t maxLimit;
    int32_t standingPosition;

    ServoCalibration()
        : trimOffset(2048)
        , trimDirection(1)
        , minLimit(0)
        , maxLimit(4095)
        , standingPosition(2048)
    {}
};

class JQCalibration
{
public:
    JQCalibration();
    ~JQCalibration() = default;

    // Access calibration data for a specific servo
    ServoCalibration& getServoCalibration(JQServoID id) { return pServoData[id]; }
    const ServoCalibration& getServoCalibration(JQServoID id) const { return pServoData[id]; }

    // Set calibration data
    void setTrimOffset(JQServoID id, int32_t offset);
    void setTrimDirection(JQServoID id, int32_t direction);
    void setLimits(JQServoID id, int32_t min, int32_t max);
    void setStandingPosition(JQServoID id, int32_t position);

    // Get calibration data
    int32_t getTrimOffset(JQServoID id) const { return pServoData[id].trimOffset; }
    int32_t getTrimDirection(JQServoID id) const { return pServoData[id].trimDirection; }
    int32_t getMinLimit(JQServoID id) const { return pServoData[id].minLimit; }
    int32_t getMaxLimit(JQServoID id) const { return pServoData[id].maxLimit; }
    int32_t getStandingPosition(JQServoID id) const { return pServoData[id].standingPosition; }

    // Save/Load calibration to/from file
    bool saveToFile(const std::string& filename) const;
    bool loadFromFile(const std::string& filename);

    // Apply calibration to all servos
    void applyToBot(class JQBot& bot);

    // Capture current positions as standing position
    void captureStandingPosition(class JQBot& bot);

    // Move bot to standing position
    void moveToStandingPosition(class JQBot& bot);

    // Initialize with default factory calibration
    void setFactoryDefaults();

private:
    ServoCalibration pServoData[12];
};

#endif
