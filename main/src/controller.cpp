#include "controller.hpp"
#include <cstdio>
#include <cmath>
#include <algorithm>

extern volatile uint8_t autoMode;

RobotController::RobotController(Robot* robotPtr, CollisionManager* collisionPtr)
    : m_robot(robotPtr), m_collision(collisionPtr) {}

const char* RobotController::getStrategyName() const {
    switch (strategy) {
        case AvoidStrategy::STOP_ONLY:        return "STOP_ONLY";
        case AvoidStrategy::CLASSIC_REV_TURN: return "CLASSIC_REV_TURN";
        case AvoidStrategy::SMART_OPEN_SPACE: return "SMART_OPEN_SPACE";
        case AvoidStrategy::SMOOTH_ARC:       return "SMOOTH_ARC";
        default:                              return "UNKNOWN";
    }
}

const char* RobotController::getActionName() const {
    switch (m_makingAction) {
        case 0:  return "0: BRAK AKCJI";
        case 1:  return "1: TURN_LEFT";
        case 2:  return "2: TURN_RIGHT";
        case 3:  return "3: ROTATE_LEFT";
        case 4:  return "4: ROTATE_RIGHT";
        case 5:  return "5: BACKWARD_TO_LEFT";
        case 6:  return "6: BACKWARD_TO_RIGHT";
        default: return "UNKNOWN";
    }
}

void RobotController::decideTurnDirection() {
    uint16_t dLeft = m_collision->getActiveToFDistMM(0);
    uint16_t dRight = m_collision->getActiveToFDistMM(2);

    if (strategy == AvoidStrategy::SMART_OPEN_SPACE || strategy == AvoidStrategy::SMOOTH_ARC) {
        // choosing side with more space
        if (dLeft != dRight) {
            m_turnRightNext = (dRight > dLeft);
            return;
        }
    }
    // turn away from colision
    m_turnRightNext = (m_lastHitSide == CollisionSide::LEFT);
}

void RobotController::driveAuto() {
    uint16_t dLeft = m_collision->getActiveToFDistMM(0);
    uint16_t dCenter = m_collision->getActiveToFDistMM(1);
    uint16_t dRight = m_collision->getActiveToFDistMM(2);
    uint8_t dBumper = m_robot->bumper->hit();

    uint16_t slowDist = m_collision->config.slowDownDist_mm;
    uint16_t hardDist = m_collision->config.hardStopDist_mm;

    int64_t actualLeftEncoderValue = m_robot->motorLeft->getSignedEncoderValue();
    int64_t actualRightEncoderValue = m_robot->motorRight->getSignedEncoderValue();
    if (slowDist <= hardDist + 20) slowDist = hardDist + 20;

    switch(m_makingAction){
        case 1: //stabilising turn left
        if(abs(actualRightEncoderValue-m_valueBuffer) > 50){
        //    m_robot->forward();
        //    if(abs(actualRightEncoderValue-m_valueBuffer) > 100){
                m_makingAction = 0;
        //    }
        }
        return;

        case 2: //stabilising turn right
        if(abs(actualLeftEncoderValue-m_valueBuffer) > 50){
        //    m_robot->forward();
        //    if(abs(actualLeftEncoderValue-m_valueBuffer) > 100){
                m_makingAction = 0;
        //    }
        }
        return;

        case 3: //rotate left
        if(abs(actualRightEncoderValue-m_valueBuffer) > 1000){
            m_robot->forward();
            m_makingAction = 0;
        }
        return;

        case 4: //rotate right
        if(abs(actualLeftEncoderValue-m_valueBuffer) > 1000){
            m_robot->forward();
            m_makingAction = 0;
        }
        return;

        case 5: //backward to left (BUMPER)
        if(abs(actualRightEncoderValue-m_valueBuffer) > 500 && m_autoModeStep == 0){
            m_robot->turnLeft();
            m_valueBuffer = actualRightEncoderValue;
            m_autoModeStep = 1;
        }else if(abs(actualRightEncoderValue-m_valueBuffer) > 300 && m_autoModeStep == 1){
            m_makingAction = 0;
            m_autoModeStep = 0;
        }
        return;

        case 6: //backward to right (BUMPER)
        if(abs(actualLeftEncoderValue-m_valueBuffer) > 500 && m_autoModeStep == 0){
            m_robot->turnRight();
            m_valueBuffer = actualLeftEncoderValue;
            m_autoModeStep = 1;
        } else if(abs(actualLeftEncoderValue-m_valueBuffer) > 300 && m_autoModeStep == 1){
            m_makingAction = 0;
            m_autoModeStep = 0;
        }
        return;

        case 7: //turn left till left wall is found
        if(dLeft < hardDist+100){
            m_makingAction = 0;
        }
        case 8: //turn right till right wall is found
        if(dRight < hardDist+100){
            m_makingAction = 0;
        }
    }

    //TODO: slow down on turning, specify basic speed - need to discuss about values
    if(dBumper == BUMPER_NONE && dCenter > hardDist && !m_makingAction){
        //NO OBSTACLE, NO MANOUVERS - CAN DRIVE
        if(dRight > hardDist+100 && m_foundWall == 2){
            //LOST RIGHT WALL
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            m_valueBuffer = actualRightEncoderValue;
            m_robot->turnLeft();
            m_makingAction = 7;
        }else if(dRight > hardDist+100 && m_foundWall == 1){
            //LOST RIGHT WALL
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            m_valueBuffer = actualLeftEncoderValue;
            m_robot->turnRight();
            m_makingAction = 8;
        }else if(dRight > hardDist+90 && dRight < hardDist+100){
            //RIGHT WALL MISSING - NEED TO STABILIZE PATH
            //TURNING RIGHT FOR A LITTLE
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            m_valueBuffer = actualLeftEncoderValue;
            m_robot->turnRight();
            m_makingAction = 2;
        }else if(dLeft > hardDist+90 && dLeft < hardDist+100){
            //LEFT WALL MISSING - NEED TO STABILIZE PATH
            //TURNING LEFT FOR A LITTLE
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            m_valueBuffer = actualRightEncoderValue;
            m_robot->turnLeft();
            m_makingAction = 1;
        }else if(dRight < hardDist){
            //TOO CLOSE RIGHT WALL - NEED TO STABILIZE PATH
            //TURNING LEFT FOR A LITTLE
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            m_valueBuffer = actualRightEncoderValue;
            m_robot->turnLeft();
            m_makingAction = 1;
        }else if(dLeft < hardDist){
            //TOO CLOSE LEFT WALL - NEED TO STABILIZE PATH
            //TURNING RIGHT FOR A LITTLE
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            m_valueBuffer = actualLeftEncoderValue;
            m_robot->turnRight();
            m_makingAction = 2;
        }else if(dCenter < slowDist){
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
        }else{
            //NO PROBLEMS
            if(m_previousSpeed){
                m_robot->speed = m_previousSpeed;
                m_robot->uploadSpeed();
                m_previousSpeed = 0;
            }
            m_robot->forward();
        }
    }else if((dCenter < hardDist+5  && !m_makingAction) || dBumper !=BUMPER_NONE){
        //THERE IS OBSTACLE
        switch(dBumper){
            case BUMPER_LEFT:
            //OBSTACLE ON LEFT, NEED TO REVERSE, AND TURN RIGHT
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            if(!m_foundWall){
                m_foundWall = 2;
            }
            m_valueBuffer = actualLeftEncoderValue;
            m_robot->backward();
            m_makingAction = 6;
            return;

            case BUMPER_RIGHT:
            //OBSTACLE ON RIGHT, NEED TO REVERSE, AND TURN LEFT
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            if(!m_foundWall){
                m_foundWall = 1;
            }
            m_valueBuffer = actualRightEncoderValue;
            m_robot->backward();
            m_makingAction = 5;
            return;

            case BUMPER_BOTH:
            //OBSTACLE IN FRONT, NEED TO REVERSE, AND TURN SOMEWHERE
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            if(!m_foundWall){
                m_foundWall = 1;
            }
            m_valueBuffer = actualRightEncoderValue;
            m_robot->backward();
            m_makingAction = 5;
            return;

        }

        if(dLeft > hardDist){
            //LEFT WALL MISSING - CAN TURN LEFT
            //ROTATE LEFT
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            if(!m_foundWall){
                m_foundWall = 1;
            }
            m_valueBuffer = actualRightEncoderValue;
            m_robot->rotateLeft();
            m_makingAction = 3;
        }else if(dRight > hardDist){
            //RIGHT WALL MISSING - CAN TURN RIGHT
            //ROTATE RIGHT
            if(m_robot->speed > 0.3){
                m_previousSpeed = m_robot->speed;
                m_robot->speed = 0.3;
                m_robot->uploadSpeed();
            }
            if(!m_foundWall){
                m_foundWall = 2;
            }
            m_valueBuffer = actualLeftEncoderValue;
            m_robot->rotateRight();
            m_makingAction = 4;
        }
    }
}

void RobotController::update() {

    if (!m_robot || !m_collision) return;

    m_collision->update();
    if(autoMode){
        driveAuto();
    } else{
        m_makingAction = 0;
        m_foundWall = 0;
        m_autoModeStep = 0;
    }

}