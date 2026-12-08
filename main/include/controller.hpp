#pragma once
#include <Arduino.h>
#include "robot.hpp"
#include "collision.hpp"
#include "webserver.hpp"

extern volatile uint8_t autoMode;

enum class AvoidStrategy : uint8_t {
    STOP_ONLY        = 0, // Stop in front of object
    CLASSIC_REV_TURN = 1, // Stop -> return -> rotate from obejct
    SMART_OPEN_SPACE = 2, // Rotate to space with more space
    SMOOTH_ARC       = 3  // Smooth travel around object
};

class RobotController {
public:
    RobotController(Robot* robotPtr, CollisionManager* collisionPtr);

    void update();

    const char* getStrategyName() const;

    // Konfigurowalne z kodu i z WWW
    AvoidStrategy strategy      = AvoidStrategy::SMOOTH_ARC;
    double   cruiseSpeed        = 0.55;
    double   slowSpeed          = 0.35;
    double   reverseSpeed       = 0.45;
    double   turnSpeed          = 0.45;
    uint32_t reverseDuration_ms = 350;
    uint32_t turnDuration_ms    = 450;

    // Gettery diagnostyczne dla WebServera
    const char* getActionName() const;
    uint8_t getMakingAction() const {return m_makingAction; }
    uint8_t getFoundWall() const { return m_foundWall; }
    int64_t getValueBuffer() const { return m_valueBuffer; }
    bool isTurnRightNext() const { return m_turnRightNext; }
    bool isManualColLatched() const { return m_manualColLatched; }
    CollisionSide getLastHitSide() const { return m_lastHitSide; }

private:
    void driveAuto();
    void decideTurnDirection();

    Robot* m_robot;
    CollisionManager* m_collision;

    CollisionSide m_lastHitSide = CollisionSide::NONE;
    bool m_turnRightNext = true;
    bool m_manualColLatched = false;
    int64_t m_valueBuffer = 0;  //buffer for data
    uint8_t m_makingAction = 0; //0-no action, 1-turn left, 2-turn right,3-rotate left, 4-rotate right, 5-backward to left, 6-backward to right
    uint8_t m_foundWall = 0; //1-right wall, 2-left wall
    uint8_t m_autoModeStep = 0; //required to combine backwards and forwards in one sequence
    double m_previousSpeed = 0.0;
};