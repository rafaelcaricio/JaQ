#include "JQAnimation.h"
#include "JQBot.h"
#include "JQServo.h"
#include "JQLeg.h"
#include <fstream>
#include <sstream>
#include <iostream>
#include <cmath>
#include <algorithm>

// ============================================================================
// JQKeyframe Implementation
// ============================================================================

JQKeyframe::JQKeyframe()
    : pTime(0.0)
{
    for (int i = 0; i < 12; i++) {
        pServoAngles[i] = 0.0;
    }
}

JQKeyframe::JQKeyframe(double time)
    : pTime(time)
{
    for (int i = 0; i < 12; i++) {
        pServoAngles[i] = 0.0;
    }
}

void JQKeyframe::setServoAngle(JQServoID id, double angleRad)
{
    pServoAngles[id] = angleRad;
}

void JQKeyframe::captureFromBot(JQBot& bot)
{
    for (int i = 0; i < 12; i++) {
        pServoAngles[i] = bot.servo((JQServoID)i).getAngle();
    }
}

void JQKeyframe::applyToBot(JQBot& bot, bool sendToHardware)
{
    for (int i = 0; i < 12; i++) {
        bot.servo((JQServoID)i).setAngle(pServoAngles[i], false);
    }

    // Update all leg positions from angles
    for (int i = 0; i < 4; i++) {
        bot.leg((JQLegID)i).updatePositionFromAngles();
    }

    if (sendToHardware) {
        for (int i = 0; i < 12; i++) {
            bot.servo((JQServoID)i).sendAngle();
        }
    }
}

JQKeyframe JQKeyframe::interpolate(const JQKeyframe& k1, const JQKeyframe& k2, double t)
{
    JQKeyframe result;
    result.pTime = k1.pTime + (k2.pTime - k1.pTime) * t;

    for (int i = 0; i < 12; i++) {
        result.pServoAngles[i] = k1.pServoAngles[i] + (k2.pServoAngles[i] - k1.pServoAngles[i]) * t;
    }

    return result;
}

std::string JQKeyframe::serialize() const
{
    std::ostringstream oss;
    oss << pTime;
    for (int i = 0; i < 12; i++) {
        oss << " " << pServoAngles[i];
    }
    return oss.str();
}

bool JQKeyframe::deserialize(const std::string& data)
{
    std::istringstream iss(data);
    if (!(iss >> pTime)) return false;

    for (int i = 0; i < 12; i++) {
        if (!(iss >> pServoAngles[i])) return false;
    }

    return true;
}


// ============================================================================
// JQAnimation Implementation
// ============================================================================

JQAnimation::JQAnimation()
    : pName("Unnamed Animation")
    , pLoop(false)
{
}

JQAnimation::JQAnimation(const std::string& name)
    : pName(name)
    , pLoop(false)
{
}

void JQAnimation::addKeyframe(const JQKeyframe& keyframe)
{
    pKeyframes.push_back(keyframe);
}

void JQAnimation::insertKeyframe(size_t index, const JQKeyframe& keyframe)
{
    if (index <= pKeyframes.size()) {
        pKeyframes.insert(pKeyframes.begin() + index, keyframe);
    }
}

void JQAnimation::removeKeyframe(size_t index)
{
    if (index < pKeyframes.size()) {
        pKeyframes.erase(pKeyframes.begin() + index);
    }
}

void JQAnimation::clearKeyframes()
{
    pKeyframes.clear();
}

double JQAnimation::getDuration() const
{
    if (pKeyframes.empty()) return 0.0;
    return pKeyframes.back().getTime();
}

void JQAnimation::findKeyframeIndices(double time, size_t& index1, size_t& index2, double& t) const
{
    if (pKeyframes.empty()) {
        index1 = index2 = 0;
        t = 0.0;
        return;
    }

    if (pKeyframes.size() == 1 || time <= pKeyframes[0].getTime()) {
        index1 = index2 = 0;
        t = 0.0;
        return;
    }

    if (time >= pKeyframes.back().getTime()) {
        index1 = index2 = pKeyframes.size() - 1;
        t = 0.0;
        return;
    }

    // Find the two keyframes to interpolate between
    for (size_t i = 0; i < pKeyframes.size() - 1; i++) {
        if (time >= pKeyframes[i].getTime() && time <= pKeyframes[i + 1].getTime()) {
            index1 = i;
            index2 = i + 1;
            double duration = pKeyframes[i + 1].getTime() - pKeyframes[i].getTime();
            if (duration > 0.0) {
                t = (time - pKeyframes[i].getTime()) / duration;
            } else {
                t = 0.0;
            }
            return;
        }
    }

    // Fallback
    index1 = index2 = 0;
    t = 0.0;
}

JQKeyframe JQAnimation::getFrameAtTime(double time) const
{
    if (pKeyframes.empty()) {
        return JQKeyframe();
    }

    size_t index1, index2;
    double t;
    findKeyframeIndices(time, index1, index2, t);

    if (index1 == index2) {
        return pKeyframes[index1];
    }

    return JQKeyframe::interpolate(pKeyframes[index1], pKeyframes[index2], t);
}

void JQAnimation::applyAtTime(JQBot& bot, double time, bool sendToHardware)
{
    JQKeyframe frame = getFrameAtTime(time);
    frame.applyToBot(bot, sendToHardware);
}

bool JQAnimation::saveToFile(const std::string& filename) const
{
    std::ofstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to save animation to: " << filename << std::endl;
        return false;
    }

    file << "# JaQ Animation File\n";
    file << "# Name: " << pName << "\n";
    file << "# Loop: " << (pLoop ? "true" : "false") << "\n";
    file << "# Format: Time Servo0 Servo1 ... Servo11 (angles in radians)\n\n";

    file << "NAME " << pName << "\n";
    file << "LOOP " << (pLoop ? "1" : "0") << "\n";
    file << "KEYFRAMES " << pKeyframes.size() << "\n";

    for (const auto& kf : pKeyframes) {
        file << kf.serialize() << "\n";
    }

    file.close();
    std::cout << "Animation saved to: " << filename << std::endl;
    return true;
}

bool JQAnimation::loadFromFile(const std::string& filename)
{
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to load animation from: " << filename << std::endl;
        return false;
    }

    pKeyframes.clear();
    std::string line;
    size_t expectedKeyframes = 0;

    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;

        std::istringstream iss(line);
        std::string command;
        iss >> command;

        if (command == "NAME") {
            std::getline(iss, pName);
            // Trim leading space
            if (!pName.empty() && pName[0] == ' ') {
                pName = pName.substr(1);
            }
        } else if (command == "LOOP") {
            int loopVal;
            iss >> loopVal;
            pLoop = (loopVal != 0);
        } else if (command == "KEYFRAMES") {
            iss >> expectedKeyframes;
        } else {
            // Try to parse as keyframe data
            JQKeyframe kf;
            if (kf.deserialize(line)) {
                pKeyframes.push_back(kf);
            }
        }
    }

    file.close();

    if (pKeyframes.size() != expectedKeyframes) {
        std::cerr << "Warning: Expected " << expectedKeyframes << " keyframes but loaded "
                  << pKeyframes.size() << std::endl;
    }

    std::cout << "Animation loaded: " << pName << " (" << pKeyframes.size() << " keyframes)" << std::endl;
    return true;
}

JQAnimation JQAnimation::createWalkCycle()
{
    JQAnimation anim("Walk Cycle");
    anim.setLoop(true);

    // Walking gait for quadruped using trot pattern
    // Trot: diagonal legs move together (FL+BR, then FR+BL)

    // Leg positions in standing pose (approximate values)
    const double hipNeutral = 0.0;
    const double kneeStanding = deg2rad(-45.0);
    const double ankleStanding = deg2rad(90.0);

    const double hipForward = deg2rad(20.0);
    const double hipBackward = deg2rad(-20.0);
    const double kneeLift = deg2rad(-20.0);
    const double kneeDown = deg2rad(-60.0);
    const double ankleUp = deg2rad(70.0);
    const double ankleDown = deg2rad(100.0);

    // Frame 0: Standing position (0.0s)
    {
        JQKeyframe kf(0.0);
        // Front Left
        kf.setServoAngle(FL_HIP, hipNeutral);
        kf.setServoAngle(FL_KNEE, kneeStanding);
        kf.setServoAngle(FL_ANKLE, ankleStanding);
        // Front Right
        kf.setServoAngle(FR_HIP, hipNeutral);
        kf.setServoAngle(FR_KNEE, kneeStanding);
        kf.setServoAngle(FR_ANKLE, ankleStanding);
        // Back Left
        kf.setServoAngle(BL_HIP, hipNeutral);
        kf.setServoAngle(BL_KNEE, kneeStanding);
        kf.setServoAngle(BL_ANKLE, ankleStanding);
        // Back Right
        kf.setServoAngle(BR_HIP, hipNeutral);
        kf.setServoAngle(BR_KNEE, kneeStanding);
        kf.setServoAngle(BR_ANKLE, ankleStanding);
        anim.addKeyframe(kf);
    }

    // Frame 1: Lift FL and BR, shift weight (0.25s)
    {
        JQKeyframe kf(0.25);
        // Front Left - lift and move forward
        kf.setServoAngle(FL_HIP, hipForward);
        kf.setServoAngle(FL_KNEE, kneeLift);
        kf.setServoAngle(FL_ANKLE, ankleUp);
        // Front Right - planted, moving back
        kf.setServoAngle(FR_HIP, hipBackward);
        kf.setServoAngle(FR_KNEE, kneeDown);
        kf.setServoAngle(FR_ANKLE, ankleDown);
        // Back Left - planted, moving back
        kf.setServoAngle(BL_HIP, hipBackward);
        kf.setServoAngle(BL_KNEE, kneeDown);
        kf.setServoAngle(BL_ANKLE, ankleDown);
        // Back Right - lift and move forward
        kf.setServoAngle(BR_HIP, hipForward);
        kf.setServoAngle(BR_KNEE, kneeLift);
        kf.setServoAngle(BR_ANKLE, ankleUp);
        anim.addKeyframe(kf);
    }

    // Frame 2: Place FL and BR down (0.5s)
    {
        JQKeyframe kf(0.5);
        // Front Left - place down forward
        kf.setServoAngle(FL_HIP, hipForward);
        kf.setServoAngle(FL_KNEE, kneeStanding);
        kf.setServoAngle(FL_ANKLE, ankleStanding);
        // Front Right - planted
        kf.setServoAngle(FR_HIP, hipBackward);
        kf.setServoAngle(FR_KNEE, kneeStanding);
        kf.setServoAngle(FR_ANKLE, ankleStanding);
        // Back Left - planted
        kf.setServoAngle(BL_HIP, hipBackward);
        kf.setServoAngle(BL_KNEE, kneeStanding);
        kf.setServoAngle(BL_ANKLE, ankleStanding);
        // Back Right - place down forward
        kf.setServoAngle(BR_HIP, hipForward);
        kf.setServoAngle(BR_KNEE, kneeStanding);
        kf.setServoAngle(BR_ANKLE, ankleStanding);
        anim.addKeyframe(kf);
    }

    // Frame 3: Lift FR and BL, shift weight (0.75s)
    {
        JQKeyframe kf(0.75);
        // Front Left - planted, moving back
        kf.setServoAngle(FL_HIP, hipBackward);
        kf.setServoAngle(FL_KNEE, kneeDown);
        kf.setServoAngle(FL_ANKLE, ankleDown);
        // Front Right - lift and move forward
        kf.setServoAngle(FR_HIP, hipForward);
        kf.setServoAngle(FR_KNEE, kneeLift);
        kf.setServoAngle(FR_ANKLE, ankleUp);
        // Back Left - lift and move forward
        kf.setServoAngle(BL_HIP, hipForward);
        kf.setServoAngle(BL_KNEE, kneeLift);
        kf.setServoAngle(BL_ANKLE, ankleUp);
        // Back Right - planted, moving back
        kf.setServoAngle(BR_HIP, hipBackward);
        kf.setServoAngle(BR_KNEE, kneeDown);
        kf.setServoAngle(BR_ANKLE, ankleDown);
        anim.addKeyframe(kf);
    }

    // Frame 4: Place FR and BL down, return to start (1.0s)
    {
        JQKeyframe kf(1.0);
        // Front Left - neutral
        kf.setServoAngle(FL_HIP, hipNeutral);
        kf.setServoAngle(FL_KNEE, kneeStanding);
        kf.setServoAngle(FL_ANKLE, ankleStanding);
        // Front Right - placed forward
        kf.setServoAngle(FR_HIP, hipForward);
        kf.setServoAngle(FR_KNEE, kneeStanding);
        kf.setServoAngle(FR_ANKLE, ankleStanding);
        // Back Left - placed forward
        kf.setServoAngle(BL_HIP, hipForward);
        kf.setServoAngle(BL_KNEE, kneeStanding);
        kf.setServoAngle(BL_ANKLE, ankleStanding);
        // Back Right - neutral
        kf.setServoAngle(BR_HIP, hipNeutral);
        kf.setServoAngle(BR_KNEE, kneeStanding);
        kf.setServoAngle(BR_ANKLE, ankleStanding);
        anim.addKeyframe(kf);
    }

    return anim;
}

JQAnimation JQAnimation::createStandingPose()
{
    JQAnimation anim("Standing Pose");
    JQKeyframe kf(0.0);

    for (int i = 0; i < 12; i += 3) {
        kf.setServoAngle((JQServoID)(i + 0), deg2rad(0.0));   // Hip
        kf.setServoAngle((JQServoID)(i + 1), deg2rad(-45.0)); // Knee
        kf.setServoAngle((JQServoID)(i + 2), deg2rad(90.0));  // Ankle
    }

    anim.addKeyframe(kf);
    return anim;
}

JQAnimation JQAnimation::createSitPose()
{
    JQAnimation anim("Sit Pose");
    JQKeyframe kf(0.0);

    // Front legs extended
    kf.setServoAngle(FL_HIP, deg2rad(0.0));
    kf.setServoAngle(FL_KNEE, deg2rad(-45.0));
    kf.setServoAngle(FL_ANKLE, deg2rad(90.0));
    kf.setServoAngle(FR_HIP, deg2rad(0.0));
    kf.setServoAngle(FR_KNEE, deg2rad(-45.0));
    kf.setServoAngle(FR_ANKLE, deg2rad(90.0));

    // Back legs folded
    kf.setServoAngle(BL_HIP, deg2rad(0.0));
    kf.setServoAngle(BL_KNEE, deg2rad(-90.0));
    kf.setServoAngle(BL_ANKLE, deg2rad(130.0));
    kf.setServoAngle(BR_HIP, deg2rad(0.0));
    kf.setServoAngle(BR_KNEE, deg2rad(-90.0));
    kf.setServoAngle(BR_ANKLE, deg2rad(130.0));

    anim.addKeyframe(kf);
    return anim;
}


// ============================================================================
// JQAnimationPlayer Implementation
// ============================================================================

JQAnimationPlayer::JQAnimationPlayer(JQBot& bot)
    : pBot(bot)
    , pAnimation(nullptr)
    , pIsPlaying(false)
    , pIsPaused(false)
    , pCurrentTime(0.0)
    , pSpeed(1.0)
{
}

void JQAnimationPlayer::setAnimation(const JQAnimation& animation)
{
    pAnimation = new JQAnimation(animation);
    pCurrentTime = 0.0;
}

void JQAnimationPlayer::play()
{
    if (!pAnimation) return;
    pIsPlaying = true;
    pIsPaused = false;
}

void JQAnimationPlayer::pause()
{
    pIsPaused = true;
}

void JQAnimationPlayer::stop()
{
    pIsPlaying = false;
    pIsPaused = false;
    pCurrentTime = 0.0;
}

void JQAnimationPlayer::update(double deltaTime)
{
    if (!pAnimation || !pIsPlaying || pIsPaused) {
        return;
    }

    pCurrentTime += deltaTime * pSpeed;

    double duration = pAnimation->getDuration();

    if (pCurrentTime >= duration) {
        if (pAnimation->isLoop()) {
            pCurrentTime = fmod(pCurrentTime, duration);
        } else {
            pCurrentTime = duration;
            pIsPlaying = false;
        }
    }

    pAnimation->applyAtTime(pBot, pCurrentTime, true);
}
