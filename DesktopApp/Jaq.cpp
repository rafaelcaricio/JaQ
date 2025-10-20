// Jaq.cpp : Defines the entry point for the application.
//

/* TODO:
 *
 * + implement RAW to Angle and Angle to Raw
 * - implement Angle to Position (Forward Kinematics)
 * - implement Position to Angle (Inverse Kinematics)
 * - add manual mode
 * - add full servo settings and emergency shutoff
 * - add keyframes
 * - add keyframe interpolation
 * - add keyframe sequences
 * - add IK and UI to move and rotate body
 * - move everything into the robot and add a remote control system (battery, DC-DC converter, switches, display, charging)
 * - add communication to rotational sensor
 * - add motor current feeedback
 * - add balance
 * - add task-based motion
 * - add reactive motion and walk cycle
 * - add vision
 * - add surface recognition and adapted walking
 * - add target recognintion
 * - add path planning
 * ...
 */

#include "Jaq.h"

#include "JaqUI.h"
#include "JQServo.h"
#include "JQLeg.h"
#include "JQBot.h"
#include "JQCalibration.h"
#include "JQAnimation.h"

#include "SCServo.h"

#define _USE_MATH_DEFINES
#include <cmath>

#include <FL/Fl_Widget.H>
#include <FL/Fl_Button.H>
#include <FL/Fl_Text_Display.H>
#include <FL/Fl_Preferences.H>
#include <FL/fl_ask.H>
#include <FL/Fl_Text_Buffer.H>
#include <unistd.h>
#include <cstring>
#include <string>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <ctime>

using namespace std;

JQBot gBot;
SCServo sc;
JQCalibration gCalibration;
JQAnimationPlayer gAnimationPlayer(gBot);

int gAppWindowX = 0x7fffffff;
int gAppWindowY = 0x7fffffff;

const std::string CALIBRATION_FILE = "jaq_calibration.txt";
const std::string ANIMATION_FILE = "jaq_animation.txt";

// Terminal logging
Fl_Text_Buffer* terminalBuffer = nullptr;
Fl_Text_Buffer* calibrationInfoBuffer = nullptr;
Fl_Text_Buffer* animationInfoBuffer = nullptr;

// Animation timer tracking
double gLastAnimationTime = 0.0;

void logToTerminal(const std::string& message) {
    if (terminalBuffer && wTerminal) {
        std::string timestamped = message + "\n";
        terminalBuffer->append(timestamped.c_str());
        // Auto-scroll to bottom
        wTerminal->scroll(terminalBuffer->count_lines(0, terminalBuffer->length()), 0);
        Fl::check(); // Process GUI events
    }
    // Also output to console
    std::cout << message << std::endl;
}

void updateAnimationInfo() {
    if (!animationInfoBuffer || !wAnimationInfo) return;

    std::ostringstream oss;

    const JQAnimation* anim = gAnimationPlayer.getAnimation();
    if (anim) {
        oss << "Animation: " << anim->getName() << "\n";
        oss << "Duration: " << anim->getDuration() << "s\n";
        oss << "Keyframes: " << anim->getKeyframeCount() << "\n";
        oss << "Loop: " << (anim->isLoop() ? "Yes" : "No") << "\n";
        oss << "Current Time: " << std::fixed << std::setprecision(2)
            << gAnimationPlayer.getCurrentTime() << "s\n";
        oss << "Speed: " << gAnimationPlayer.getSpeed() << "x\n";
        oss << "Status: " << (gAnimationPlayer.isPlaying() ? "PLAYING" :
                              (gAnimationPlayer.isPaused() ? "PAUSED" : "STOPPED"));
    } else {
        oss << "No animation loaded.\n\n";
        oss << "Click a preset button (Walk/Stand/Sit)\n";
        oss << "or load from file to begin.";
    }

    animationInfoBuffer->text(oss.str().c_str());
}

// Timer callback for animation playback (called at ~30 FPS)
void animationTimerCB(void*) {
    static double lastTime = 0.0;
    double currentTime = (double)clock() / CLOCKS_PER_SEC;
    double deltaTime = currentTime - lastTime;

    if (lastTime == 0.0) {
        deltaTime = 1.0 / 30.0; // First frame
    }

    lastTime = currentTime;

    // Update animation player
    gAnimationPlayer.update(deltaTime);

    // Update UI for all legs if animation is playing
    if (gAnimationPlayer.isPlaying()) {
        for (int i = 0; i < 4; i++) {
            JQLeg& leg = gBot.leg((JQLegID)i);
            updateLegAngleUI(&leg);
            updateLegPositionUI(&leg);
        }
    }

    // Update animation info display
    updateAnimationInfo();

    // Schedule next timer call
    Fl::repeat_timeout(1.0 / 30.0, animationTimerCB);
}


// ---- Calibration -----------------------------------------------------------
/**
 * Load calibration data from file.
 * This function applies the calibration to all servos.
 */
void loadCalibration()
{
    if (gCalibration.loadFromFile(CALIBRATION_FILE)) {
        gCalibration.applyToBot(gBot);
        logToTerminal("Calibration loaded and applied successfully");
    } else {
        logToTerminal("Using factory default calibration");
        gCalibration.applyToBot(gBot);
    }
}

/**
 * Save calibration data to file.
 */
void writeCalibration()
{
    if (gCalibration.saveToFile(CALIBRATION_FILE)) {
        logToTerminal("Calibration saved successfully");
    } else {
        logToTerminal("ERROR: Failed to save calibration");
    }
}


void updateLegPositionUI(JQLeg* leg)
{
    int32_t ix = (int32_t)leg->ID() * 3;
    wPosition[ix]->value(leg->getX());
    wPosition[ix + 1]->value(leg->getY());
    wPosition[ix + 2]->value(leg->getZ());
}

void updateLegAngleUI(JQLeg* leg)
{
    JQServo* servo;
    servo = leg->getHipServo();
    wRawAngle[servo->ID()]->value(servo->getAngleRaw());
    wAngle[servo->ID()]->value(servo->getAngleDeg());
    servo = leg->getKneeServo();
    wRawAngle[servo->ID()]->value(servo->getAngleRaw());
    wAngle[servo->ID()]->value(servo->getAngleDeg());
    servo = leg->getAnkleServo();
    wRawAngle[servo->ID()]->value(servo->getAngleRaw());
    wAngle[servo->ID()]->value(servo->getAngleDeg());
}



// ---- Callbacks -------------------------------------------------------------

void quitCB(Fl_Widget *w, void*)
{
    closeComCB(nullptr, nullptr);
    w->hide();
}


void openComCB(Fl_Button*, void*)
{
    const char* portName = wComName->value();
    logToTerminal("\n=== OPENING SERIAL CONNECTION ===");
    logToTerminal(std::string("[GUI] Attempting to open port: ") + portName);
    
    if (strlen(portName) == 0) {
        logToTerminal("[GUI ERROR] No port name specified!");
        return;
    }
    
    sc.End = 0;
    int ret = sc.open(portName);
    
    if (ret > 0) {
        logToTerminal("[GUI] Serial port opened successfully");
        
        // Test initial communication
        logToTerminal("[GUI] Testing servo communication...");
        ret = sc.Ping(1);
        
        if (ret == 1) {
            logToTerminal("[GUI] SUCCESS: Servo ID 1 responded to ping");
        } else {
            logToTerminal("[GUI] WARNING: Servo ID 1 did not respond to ping");
        }
        
        usleep(100000);
        logToTerminal("[GUI] Running communication test...");
        testComCB(nullptr, nullptr);
        usleep(100000);
        
        logToTerminal("[GUI] Enabling servo power...");
        servosPowerOnCB(nullptr, nullptr);
        
    } else {
        logToTerminal(std::string("[GUI ERROR] Failed to open serial port: ") + portName);
        logToTerminal("[GUI] Check that:");
        logToTerminal("  - Port exists and is accessible");
        logToTerminal("  - You have permission to access the port");
        logToTerminal("  - Port is not in use by another application");
        logToTerminal("  - Servo hardware is connected and powered");
    }
}

void servosPowerOnCB(Fl_Button*, void*)
{
    if (!sc.isOpen()) {
        std::cout << "[GUI ERROR] Cannot enable servos - serial port not open" << std::endl;
        return;
    }
    
    std::cout << "[GUI] Enabling torque for servos 1-12..." << std::endl;
    int successCount = 0;
    
    for (int i = 1; i <= 12; i++) {
        int result = sc.EnableTorque(i, 1);
        if (result == 1) {
            successCount++;
            std::cout << "[GUI] Servo " << i << ": Torque enabled" << std::endl;
        } else {
            std::cout << "[GUI] Servo " << i << ": Failed to enable torque" << std::endl;
        }
    }
    
    std::cout << "[GUI] Torque enable complete: " << successCount << "/12 servos responded" << std::endl;
}

void servosPowerOffCB(Fl_Button*, void*)
{
    if (!sc.isOpen()) {
        std::cout << "[GUI ERROR] Cannot disable servos - serial port not open" << std::endl;
        return;
    }
    
    std::cout << "[GUI] Disabling torque for servos 1-12..." << std::endl;
    int successCount = 0;
    
    for (int i = 1; i <= 12; i++) {
        int result = sc.EnableTorque(i, 0);
        if (result == 1) {
            successCount++;
            std::cout << "[GUI] Servo " << i << ": Torque disabled" << std::endl;
        } else {
            std::cout << "[GUI] Servo " << i << ": Failed to disable torque" << std::endl;
        }
    }
    
    std::cout << "[GUI] Torque disable complete: " << successCount << "/12 servos responded" << std::endl;
}

void testComCB(Fl_Button*, void*)
{
    if (!sc.isOpen()) {
        std::cout << "[GUI ERROR] Cannot test communication - serial port not open" << std::endl;
        return;
    }
    
    std::cout << "\n=== TESTING SERVO COMMUNICATION ===" << std::endl;
    int responseCount = 0;
    
    // read all servo positions and fill the corresponding sliders with that value
    for (int i = 0; i < 12; i++) {
        JQServo& servo = gBot.servo((JQServoID)i);
        std::cout << "[GUI] Reading position from servo " << (i+1) << "..." << std::endl;
        
        int pos = servo.requestAngle();
        if (pos != -1) {
            servo.setAngleRaw(pos, false);
            responseCount++;
            std::cout << "[GUI] Servo " << (i+1) << ": Position = " << pos << std::endl;
        } else {
            std::cout << "[GUI] Servo " << (i+1) << ": No response or error" << std::endl;
        }
    }

    std::cout << "[GUI] Communication test complete: " << responseCount << "/12 servos responded" << std::endl;

    // update all sliders based on the values read from the servos
    for (int i = 0; i < 4; i++) {
        JQLeg& leg = gBot.leg((JQLegID)i);
        leg.updatePositionFromAngles();
        updateLegAngleUI(&leg);
        updateLegPositionUI(&leg);
    }
    
    std::cout << "[GUI] UI updated with servo positions" << std::endl;
}

void closeComCB(Fl_Button*, void*)
{
    if (sc.isOpen()) {
        std::cout << "\n=== CLOSING SERIAL CONNECTION ===" << std::endl;
        std::cout << "[GUI] Disabling all servos before closing..." << std::endl;
        servosPowerOffCB(nullptr, nullptr);
        usleep(100000);
        std::cout << "[GUI] Closing serial port..." << std::endl;
        sc.close();
        std::cout << "[GUI] Serial connection closed" << std::endl;
    } else {
        std::cout << "[GUI] Serial port already closed" << std::endl;
    }
}


void calibrateCB(Fl_Button*, void*)
{
#if 0
    const int DEG90 = (int)(90.0 / 360.0 * 4096);
    const int DEG45 = (int)(45.0 / 360.0 * 4096);
    static int preset[13] = { 0,  DEG90, DEG90, DEG90, DEG90,  -DEG45, -DEG45, -DEG45, -DEG45,  0, 0, 0, 0 };

    const char *code = fl_input("This will overwrite previous calibrations.\nPlease enter calibration security code.\n(Hint: it's 9999)");
    if (code && strcmp(code, "9999") == 0) {
        for (int i = 1; i <= 12; i++) {
            int raw = (int)wRawAngle[i]->value();
            gServoCal[i] = raw - gServoDir[i] * preset[i];
            //wAngle[i]->value((wRawAngle[i]->value() - gServoCal[i]) * gServoDir[i] / 4096.0 * 360.0);
        }
        // store new calibration data in database
        writeCalibration();
        // update all vanilla sliders based on raw values and calibration
        rawToVanilla();
        // update all positions based on the vanilla sliders
        angleToPosition();
        fl_message("Calibration overwritten");
    }
#endif
}

void setRawAngleCB(Fl_Value_Slider* w, long ix)
{
    JQServo &servo = gBot.servo((JQServoID)ix);

    // update the servo (also calculates AngleRad and Leg Positions)
    servo.setAngleRaw((int32_t)w->value());

    // update the UI
    wAngle[servo.ID()]->value(servo.getAngleDeg());
    updateLegPositionUI(servo.leg());

    servo.sendAngle();
}

void setAngleCB(Fl_Value_Slider* w, long ix)
{
    JQServo& servo = gBot.servo((JQServoID)ix);

    // update the servo (also calculates AngleRad and Leg Positions)
    servo.setAngleDeg(w->value());

    // update the UI
    wRawAngle[servo.ID()]->value(servo.getAngleRaw());
    updateLegPositionUI(servo.leg());

    servo.sendAngle();
}

void setPositionCB(Fl_Value_Slider* w, long ix)
{
    JQLeg& leg = gBot.leg(JQLegID(ix / 3));

    // update the leg (also calculates all angles)
    switch (ix % 3) {
    case 0: leg.setX(w->value()); break;
    case 1: leg.setY(w->value()); break;
    case 2: leg.setZ(w->value()); wAllZ->value(w->value()); break;
    }

    // update the UI
    updateLegAngleUI(&leg);

    // update servo positions
    leg.getHipServo()->sendAngle();
    leg.getKneeServo()->sendAngle();
    leg.getAnkleServo()->sendAngle();
}

void setAllZCB(Fl_Value_Slider* w, void*)
{
    double z = w->value();
    wPosition[2]->value(z);
    wPosition[2]->do_callback();
    wPosition[5]->value(z);
    wPosition[5]->do_callback();
    wPosition[8]->value(z);
    wPosition[8]->do_callback();
    wPosition[11]->value(z);
    wPosition[11]->do_callback();
#if 0
    int ix;
    for (ix = 1; ix <= 4; ix++) {
        wPosition[ix]->value(z);
    }
    positionToAngle();
    vanillaToRaw();
    uint32_t t0 = GetTickCount();
    for (ix = 1; ix <= 4; ix++) {
        sc.RegWritePos(ix, wRawAngle[ix]->value(), 0, 0);
        sc.RegWritePos(ix+4, wRawAngle[ix+4]->value(), 0, 0);
        sc.RegWritePos(ix+8, wRawAngle[ix+8]->value(), 0, 0);
        //sc.writeWord(ix, 42, wRawAngle[ix]->value());
        //sc.writeWord(ix + 4, 42, wRawAngle[ix + 4]->value());
        //sc.writeWord(ix + 8, 42, wRawAngle[ix + 8]->value());
    }
    sc.RegWriteAction();
    uint32_t t1 = GetTickCount();
    wTerminal->printf("That took %dms.\n", t1 - t0);
#endif
    Fl::flush(); // FIXME: ouch!
}


// ---- Calibration Callbacks -------------------------------------------------

void captureStandingPositionCB(Fl_Button*, void*)
{
    logToTerminal("\n=== CAPTURING STANDING POSITION ===");

    if (!sc.isOpen()) {
        logToTerminal("[ERROR] Serial port not open. Please connect first.");
        fl_alert("Serial port not open!\nPlease connect to the robot first.");
        return;
    }

    // First read all current servo positions
    logToTerminal("Reading current servo positions...");
    int responseCount = 0;

    for (int i = 0; i < 12; i++) {
        JQServo& servo = gBot.servo((JQServoID)i);
        int pos = servo.requestAngle();
        if (pos != -1) {
            servo.setAngleRaw(pos, false);
            responseCount++;
        }
    }

    logToTerminal(std::string("Read ") + std::to_string(responseCount) + "/12 servo positions");

    if (responseCount < 12) {
        logToTerminal("[WARNING] Not all servos responded. Standing position may be incomplete.");
    }

    // Capture the standing position
    gCalibration.captureStandingPosition(gBot);
    logToTerminal("Standing position captured successfully");
    logToTerminal("Remember to save calibration to make this permanent!");

    fl_message("Standing position captured!\n\nRemember to click 'Save Calibration' to save this to file.");
}

void moveToStandingPositionCB(Fl_Button*, void*)
{
    logToTerminal("\n=== MOVING TO STANDING POSITION ===");

    if (!sc.isOpen()) {
        logToTerminal("[ERROR] Serial port not open. Please connect first.");
        fl_alert("Serial port not open!\nPlease connect to the robot first.");
        return;
    }

    // Move to standing position
    gCalibration.moveToStandingPosition(gBot);

    // Send all angles to the servos
    for (int i = 0; i < 12; i++) {
        gBot.servo((JQServoID)i).sendAngle();
    }

    // Update UI
    for (int i = 0; i < 4; i++) {
        JQLeg& leg = gBot.leg((JQLegID)i);
        updateLegAngleUI(&leg);
        updateLegPositionUI(&leg);
    }

    logToTerminal("Robot moved to standing position");
}

void saveCalibrationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== SAVING CALIBRATION ===");
    writeCalibration();
    fl_message("Calibration saved to:\n%s", CALIBRATION_FILE.c_str());
}

void loadCalibrationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== LOADING CALIBRATION ===");
    loadCalibration();

    // Update UI with new calibration
    for (int i = 0; i < 4; i++) {
        JQLeg& leg = gBot.leg((JQLegID)i);
        leg.updatePositionFromAngles();
        updateLegAngleUI(&leg);
        updateLegPositionUI(&leg);
    }

    fl_message("Calibration loaded from:\n%s", CALIBRATION_FILE.c_str());
}

void resetCalibrationCB(Fl_Button*, void*)
{
    int result = fl_choice(
        "This will reset all calibration data to factory defaults.\n"
        "Any unsaved changes will be lost!\n\n"
        "Are you sure you want to continue?",
        "Cancel", "Reset to Defaults", nullptr
    );

    if (result == 1) {
        logToTerminal("\n=== RESETTING TO FACTORY DEFAULTS ===");
        gCalibration.setFactoryDefaults();
        gCalibration.applyToBot(gBot);

        // Update UI
        for (int i = 0; i < 4; i++) {
            JQLeg& leg = gBot.leg((JQLegID)i);
            leg.updatePositionFromAngles();
            updateLegAngleUI(&leg);
            updateLegPositionUI(&leg);
        }

        logToTerminal("Calibration reset to factory defaults");
        logToTerminal("Remember to save calibration if you want to keep these defaults!");
        fl_message("Calibration reset to factory defaults.\n\nRemember to save if you want to keep this!");
    }
}


// ---- Animation Callbacks ---------------------------------------------------

void playAnimationCB(Fl_Button*, void*)
{
    if (!gAnimationPlayer.getAnimation()) {
        logToTerminal("[ANIMATION] No animation loaded. Load an animation first.");
        fl_alert("No animation loaded!\nPlease load an animation first.");
        return;
    }

    logToTerminal("\n=== PLAYING ANIMATION ===");
    gAnimationPlayer.play();
    updateAnimationInfo();
}

void pauseAnimationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== PAUSING ANIMATION ===");
    gAnimationPlayer.pause();
    updateAnimationInfo();
}

void stopAnimationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== STOPPING ANIMATION ===");
    gAnimationPlayer.stop();
    updateAnimationInfo();
}

void loadWalkAnimationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== LOADING WALK CYCLE ANIMATION ===");

    JQAnimation walkAnim = JQAnimation::createWalkCycle();
    gAnimationPlayer.setAnimation(walkAnim);

    logToTerminal("Walk cycle animation loaded");
    logToTerminal("Duration: " + std::to_string(walkAnim.getDuration()) + "s");
    logToTerminal("Keyframes: " + std::to_string(walkAnim.getKeyframeCount()));
    logToTerminal("Click 'Play' to start walking!");

    updateAnimationInfo();
}

void loadStandAnimationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== LOADING STANDING POSE ===");

    JQAnimation standAnim = JQAnimation::createStandingPose();
    gAnimationPlayer.setAnimation(standAnim);

    logToTerminal("Standing pose loaded");

    // Apply the pose immediately
    gAnimationPlayer.play();
    gAnimationPlayer.update(0.0);
    gAnimationPlayer.stop();

    // Update UI
    for (int i = 0; i < 4; i++) {
        JQLeg& leg = gBot.leg((JQLegID)i);
        updateLegAngleUI(&leg);
        updateLegPositionUI(&leg);
    }

    updateAnimationInfo();
}

void loadSitAnimationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== LOADING SIT POSE ===");

    JQAnimation sitAnim = JQAnimation::createSitPose();
    gAnimationPlayer.setAnimation(sitAnim);

    logToTerminal("Sit pose loaded");

    // Apply the pose immediately
    gAnimationPlayer.play();
    gAnimationPlayer.update(0.0);
    gAnimationPlayer.stop();

    // Update UI
    for (int i = 0; i < 4; i++) {
        JQLeg& leg = gBot.leg((JQLegID)i);
        updateLegAngleUI(&leg);
        updateLegPositionUI(&leg);
    }

    updateAnimationInfo();
}

void captureKeyframeCB(Fl_Button*, void*)
{
    logToTerminal("\n=== CAPTURING KEYFRAME ===");

    JQAnimation* anim = gAnimationPlayer.getAnimation();
    if (!anim) {
        logToTerminal("[ERROR] No animation loaded. Create or load an animation first.");
        fl_alert("No animation loaded!\nPlease load an animation before capturing keyframes.");
        return;
    }

    // Capture current state
    JQKeyframe kf;
    kf.captureFromBot(gBot);

    // Set time to end of animation
    double time = anim->getDuration();
    const char* timeStr = fl_input("Enter keyframe time (seconds):", std::to_string(time).c_str());

    if (timeStr) {
        time = std::atof(timeStr);
        kf.setTime(time);
        anim->addKeyframe(kf);

        logToTerminal("Keyframe captured at time: " + std::to_string(time) + "s");
        logToTerminal("Total keyframes: " + std::to_string(anim->getKeyframeCount()));

        updateAnimationInfo();
    }
}

void saveAnimationCB(Fl_Button*, void*)
{
    logToTerminal("\n=== SAVING ANIMATION ===");

    JQAnimation* anim = gAnimationPlayer.getAnimation();
    if (!anim) {
        logToTerminal("[ERROR] No animation loaded to save.");
        fl_alert("No animation loaded to save!");
        return;
    }

    if (anim->saveToFile(ANIMATION_FILE)) {
        logToTerminal("Animation saved successfully to: " + ANIMATION_FILE);
        fl_message("Animation saved to:\n%s", ANIMATION_FILE.c_str());
    } else {
        logToTerminal("[ERROR] Failed to save animation");
        fl_alert("Failed to save animation!");
    }
}

void loadAnimationFileCB(Fl_Button*, void*)
{
    logToTerminal("\n=== LOADING ANIMATION FROM FILE ===");

    JQAnimation loadedAnim;
    if (loadedAnim.loadFromFile(ANIMATION_FILE)) {
        gAnimationPlayer.setAnimation(loadedAnim);
        logToTerminal("Animation loaded successfully from: " + ANIMATION_FILE);
        updateAnimationInfo();
    } else {
        logToTerminal("[ERROR] Failed to load animation from: " + ANIMATION_FILE);
        fl_alert("Failed to load animation from:\n%s\n\nFile may not exist.", ANIMATION_FILE.c_str());
    }
}

void animationSpeedCB(Fl_Value_Slider* w, void*)
{
    double speed = w->value();
    gAnimationPlayer.setSpeed(speed);
    logToTerminal("Animation speed set to: " + std::to_string(speed) + "x");
    updateAnimationInfo();
}


int main(int argc, char** argv)
{
    Fl_Window* win = createMainWindow();
    if (gAppWindowX != 0x7fffffff) win->position(gAppWindowX, gAppWindowY);

    // Initialize terminal buffer
    terminalBuffer = new Fl_Text_Buffer();
    wTerminal->buffer(terminalBuffer);

    // Initialize calibration info buffer
    calibrationInfoBuffer = new Fl_Text_Buffer();
    wCalibrationInfo->buffer(calibrationInfoBuffer);
    calibrationInfoBuffer->text(
        "CALIBRATION WORKFLOW:\n\n"
        "1. Connect to robot and move it to desired standing position\n"
        "2. Click 'Capture Standing Position' to save current pose\n"
        "3. Click 'Save Calibration' to write to file\n"
        "4. Use 'Move to Standing Position' to test saved pose\n"
        "5. Use 'Load Calibration' to reload from file\n"
        "6. Use 'Reset to Factory Defaults' to undo changes\n\n"
        "Calibration file: jaq_calibration.txt"
    );

    // Initialize animation info buffer
    animationInfoBuffer = new Fl_Text_Buffer();
    wAnimationInfo->buffer(animationInfoBuffer);
    updateAnimationInfo();

    // Load calibration data from last session
    loadCalibration();

    for (int i = 0; i < 4; i++) {
        JQLeg& leg = gBot.leg((JQLegID)i);
        leg.updatePositionFromAngles();
        updateLegAngleUI(&leg);
        updateLegPositionUI(&leg);
    }

    win->show(argc, argv);
    win->callback(quitCB);

    // Welcome message
    logToTerminal("=== JAQ ROBOT CONTROL APPLICATION ===");
    logToTerminal("Enter serial port name and click 'Open' to connect");
    logToTerminal("Example ports: /dev/ttyUSB0, /dev/ttyACM0 (Linux/macOS)");
    logToTerminal("\nAnimation tab: Create walking animations and poses!");

    // Start animation timer
    Fl::add_timeout(1.0 / 30.0, animationTimerCB);

    Fl::lock();
    Fl::run();

    // Cleanup
    delete terminalBuffer;
    delete calibrationInfoBuffer;
    delete animationInfoBuffer;
    return 0;
}
