#pragma once
#include <stdint.h>
#include "robot.hpp"

struct OdometryConfig {
    float wheelDiameter_mm = 70.0f;   // wheel diameter
    float wheelBase_mm     = 220.0f;  // wheelbase
    float ticksPerRevLeft  = 600.0f;  // impulse per rotate left
    float ticksPerRevRight = 600.0f;  // impulse per rotate right
    bool  invertLeft       = false;
    bool  invertRight      = true;
};

struct RobotPose {
    float x_mm            = 0.0f; // Forward (+)
    float y_mm            = 0.0f; // Left (+)
    float theta_rad       = 0.0f; // angle in radians [-PI, PI], left (+)
    float totalDist_mm    = 0.0f;
    float linearVel_mms   = 0.0f;
    float angularVel_degs = 0.0f;
};

class Odometry {
private:
    Motor* m_left;
    Motor* m_right;
    OdometryConfig* m_cfg;
    RobotPose m_pose;
    Robot* m_robot;

    int64_t m_prevLeftTicks  = 0;
    int64_t m_prevRightTicks = 0;
    uint32_t m_prevUpdate_ms = 0;

    float m_calibrationDataLeft[10] = {1209.7,1216.3,1219.0,1219.2,1221.1,1223.0,1225.3,1228.4,1230.3,1231.1};
    float m_calibrationDataRight[10] = {1223.2,1215.3,1216.1,1215.5,1216.7,1217.4,1217.4,1218.4,1219.0,1220.3};

    static float normalizeAngle(float rad);

public:
    Odometry(Robot* robot, OdometryConfig* cfg = 0);

    void update();
    void reset(bool alsoResetEncoders = true);

    RobotPose getPose() const { return m_pose; }
    float getThetaDeg() const;
    OdometryConfig* getConfig() const { return m_cfg; };
};