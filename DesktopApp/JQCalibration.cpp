#include "JQCalibration.h"
#include "JQBot.h"
#include "JQServo.h"
#include <fstream>
#include <iostream>
#include <sstream>

JQCalibration::JQCalibration()
{
    setFactoryDefaults();
}

void JQCalibration::setFactoryDefaults()
{
    // Factory default trim values (from JQServo.cpp)
    static int32_t trimOffsetLUT[] = { 1240, 2839, 2885, 1263, 1193, 2951, 3025, 1142, 2074, 2089, 2071, 2048 };
    static int32_t trimDirectionLUT[] = { 1, -1, -1, 1, -1, 1, 1, -1, -1, -1, 1, 1 };
    static int32_t standingPosLUT[] = { 2048, 1024, 3072, 2048, 1024, 3072, 2048, 1024, 3072, 2048, 1024, 3072 };

    for (int i = 0; i < 12; i++) {
        pServoData[i].trimOffset = trimOffsetLUT[i];
        pServoData[i].trimDirection = trimDirectionLUT[i];
        pServoData[i].minLimit = 100;
        pServoData[i].maxLimit = 3995;
        pServoData[i].standingPosition = standingPosLUT[i];
    }
}

void JQCalibration::setTrimOffset(JQServoID id, int32_t offset)
{
    pServoData[id].trimOffset = offset;
}

void JQCalibration::setTrimDirection(JQServoID id, int32_t direction)
{
    pServoData[id].trimDirection = direction;
}

void JQCalibration::setLimits(JQServoID id, int32_t min, int32_t max)
{
    pServoData[id].minLimit = min;
    pServoData[id].maxLimit = max;
}

void JQCalibration::setStandingPosition(JQServoID id, int32_t position)
{
    pServoData[id].standingPosition = position;
}

bool JQCalibration::saveToFile(const std::string& filename) const
{
    std::ofstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open calibration file for writing: " << filename << std::endl;
        return false;
    }

    // Write header
    file << "# JaQ Robot Calibration File\n";
    file << "# Format: ServoID TrimOffset TrimDirection MinLimit MaxLimit StandingPosition\n";
    file << "# DO NOT EDIT unless you know what you're doing\n\n";

    // Write calibration data for each servo
    static const char* servoNames[] = {
        "FL_HIP", "FL_KNEE", "FL_ANKLE",
        "FR_HIP", "FR_KNEE", "FR_ANKLE",
        "BL_HIP", "BL_KNEE", "BL_ANKLE",
        "BR_HIP", "BR_KNEE", "BR_ANKLE"
    };

    for (int i = 0; i < 12; i++) {
        file << servoNames[i] << " "
             << pServoData[i].trimOffset << " "
             << pServoData[i].trimDirection << " "
             << pServoData[i].minLimit << " "
             << pServoData[i].maxLimit << " "
             << pServoData[i].standingPosition << "\n";
    }

    file.close();
    std::cout << "Calibration saved to: " << filename << std::endl;
    return true;
}

bool JQCalibration::loadFromFile(const std::string& filename)
{
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open calibration file for reading: " << filename << std::endl;
        std::cerr << "Using factory defaults instead." << std::endl;
        setFactoryDefaults();
        return false;
    }

    std::string line;
    int servoIndex = 0;

    while (std::getline(file, line) && servoIndex < 12) {
        // Skip comments and empty lines
        if (line.empty() || line[0] == '#') {
            continue;
        }

        std::istringstream iss(line);
        std::string servoName;
        int32_t trimOffset, trimDirection, minLimit, maxLimit, standingPos;

        if (iss >> servoName >> trimOffset >> trimDirection >> minLimit >> maxLimit >> standingPos) {
            pServoData[servoIndex].trimOffset = trimOffset;
            pServoData[servoIndex].trimDirection = trimDirection;
            pServoData[servoIndex].minLimit = minLimit;
            pServoData[servoIndex].maxLimit = maxLimit;
            pServoData[servoIndex].standingPosition = standingPos;
            servoIndex++;
        }
    }

    file.close();

    if (servoIndex != 12) {
        std::cerr << "Warning: Calibration file incomplete (only " << servoIndex << " servos). Using factory defaults." << std::endl;
        setFactoryDefaults();
        return false;
    }

    std::cout << "Calibration loaded from: " << filename << std::endl;
    return true;
}

void JQCalibration::applyToBot(JQBot& bot)
{
    for (int i = 0; i < 12; i++) {
        JQServo& servo = bot.servo((JQServoID)i);
        servo.setTrim(pServoData[i].trimOffset, pServoData[i].trimDirection);
    }
    std::cout << "Calibration applied to all servos" << std::endl;
}

void JQCalibration::captureStandingPosition(JQBot& bot)
{
    for (int i = 0; i < 12; i++) {
        JQServo& servo = bot.servo((JQServoID)i);
        pServoData[i].standingPosition = servo.getAngleRaw();
    }
    std::cout << "Standing position captured from current robot state" << std::endl;
}

void JQCalibration::moveToStandingPosition(JQBot& bot)
{
    for (int i = 0; i < 12; i++) {
        JQServo& servo = bot.servo((JQServoID)i);
        servo.setAngleRaw(pServoData[i].standingPosition, false);
    }
    // Update all leg positions after all servos are set
    for (int i = 0; i < 4; i++) {
        bot.leg((JQLegID)i).updatePositionFromAngles();
    }
    std::cout << "Robot moved to standing position" << std::endl;
}
