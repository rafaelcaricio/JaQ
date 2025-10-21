#ifndef JQ_ANIMATION_H
#define JQ_ANIMATION_H

#include "JQMisc.h"
#include "JQServo.h"
#include "JQBot.h"
#include <string>
#include <vector>

// Stores a single pose/keyframe for all 12 servos
class JQKeyframe
{
public:
    JQKeyframe();
    JQKeyframe(double time);
    ~JQKeyframe() = default;

    // Time management
    void setTime(double seconds) { pTime = seconds; }
    double getTime() const { return pTime; }

    // Servo angle storage (in radians)
    void setServoAngle(JQServoID id, double angleRad);
    double getServoAngle(JQServoID id) const { return pServoAngles[id]; }

    // Capture current state from bot
    void captureFromBot(JQBot& bot);

    // Apply this keyframe to bot
    void applyToBot(JQBot& bot, bool sendToHardware = true);

    // Interpolation between keyframes
    static JQKeyframe interpolate(const JQKeyframe& k1, const JQKeyframe& k2, double t);

    // File I/O
    std::string serialize() const;
    bool deserialize(const std::string& data);

private:
    double pTime;           // Time in seconds from animation start
    double pServoAngles[12]; // Angles in radians for all 12 servos
};


// Manages a sequence of keyframes
class JQAnimation
{
public:
    JQAnimation();
    JQAnimation(const std::string& name);
    ~JQAnimation() = default;

    // Name management
    void setName(const std::string& name) { pName = name; }
    std::string getName() const { return pName; }

    // Keyframe management
    void addKeyframe(const JQKeyframe& keyframe);
    void insertKeyframe(size_t index, const JQKeyframe& keyframe);
    void removeKeyframe(size_t index);
    void clearKeyframes();
    size_t getKeyframeCount() const { return pKeyframes.size(); }
    JQKeyframe& getKeyframe(size_t index) { return pKeyframes[index]; }
    const JQKeyframe& getKeyframe(size_t index) const { return pKeyframes[index]; }

    // Animation properties
    double getDuration() const;
    void setLoop(bool loop) { pLoop = loop; }
    bool isLoop() const { return pLoop; }

    // Playback
    JQKeyframe getFrameAtTime(double time) const;
    void applyAtTime(JQBot& bot, double time, bool sendToHardware = true);

    // File I/O
    bool saveToFile(const std::string& filename) const;
    bool loadFromFile(const std::string& filename);

    // Predefined animations
    static JQAnimation createWalkCycle();
    static JQAnimation createStandingPose();
    static JQAnimation createSitPose();

private:
    std::string pName;
    std::vector<JQKeyframe> pKeyframes;
    bool pLoop;

    // Helper to find keyframe indices for interpolation
    void findKeyframeIndices(double time, size_t& index1, size_t& index2, double& t) const;
};


// Animation player that handles playback timing
class JQAnimationPlayer
{
public:
    JQAnimationPlayer(JQBot& bot);
    ~JQAnimationPlayer() = default;

    // Load animation
    void setAnimation(const JQAnimation& animation);
    JQAnimation* getAnimation() { return pAnimation; }
    const JQAnimation* getAnimation() const { return pAnimation; }

    // Playback control
    void play();
    void pause();
    void stop();
    void setSpeed(double speed) { pSpeed = speed; }
    double getSpeed() const { return pSpeed; }

    // State
    bool isPlaying() const { return pIsPlaying; }
    bool isPaused() const { return pIsPaused; }
    double getCurrentTime() const { return pCurrentTime; }
    void setCurrentTime(double time) { pCurrentTime = time; }

    // Update function to be called periodically
    void update(double deltaTime);

private:
    JQBot& pBot;
    JQAnimation* pAnimation;
    bool pIsPlaying;
    bool pIsPaused;
    double pCurrentTime;
    double pSpeed;
};

#endif
