#include "custom/auton.hpp"
#include "custom/MclTracking.hpp"
#include "custom/RclTracking.hpp"
#include "custom/configs.hpp"
#include "custom/util_funcs.hpp"
#include "custom/lift_control.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "pros/rtos.hpp"
#include <cmath>

void testPid(){
    chassis.setPose(0, 0, 0);
    moveForward(24, 1500, 127, 1, false);
    chassis.turnToHeading(90, 1500, {}, false);
    moveForward(-24, 1500, 127, 1, false);
    chassis.turnToHeading(270, 1500, {}, false);
}
void toggle() {
    moveForward(15, 400, 127, 100, true);
    moveForward(-5, 300, 127, 60, true);
}

void left5pin() {
    // Initialize
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose(57, 6.75, 90);

    closeClaw();
    MclMain.setObstacles(&leftAutonObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    MclMain.disableSens(BACK);
    
    // Toggle
    enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[THIRD_STACK]); // THIRD_STACK
    startClawIntake(80);  // start intaking the pin
    pros::delay(700);

    // Score first pin
    leftMotors.move(-15);
    rightMotors.move(-127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    pros::delay(1000);
    leftMotors.move(-30);
    rightMotors.move(-15);
    openClaw(150, 127);
    pros::delay(100);
    MclMain.setAllianceBaseScored(2, true);

    // Back up then grab second pin
    chassis.moveToPoint(39, 11, 450, {}, true);
    chassis.turnToPoint(23.5, 23.5, 350, {.forwards = false}, true);
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    chassis.moveToPoint(23.5, 23.5, 700, {.forwards = false, .maxSpeed = 50}, true);
    startClawIntake(127);
    pros::delay(200);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 12.0f, 1000, 100);
    pros::delay(500);

    // Score second pin
    MclMain.setPinAndCupDisability(3, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.turnToHeading(240, 400, {}, true);
    chassis.moveToPoint(47, 23.5, 500, {.forwards = false}, true);
    chassis.moveToPoint(47, 23.5, 600, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    pros::delay(500);
    openClaw(150, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Grab third pin
    chassis.moveToPoint(38, 38, 900, {}, true);
    openClaw(150, 127);
    chassis.turnToPoint(47.5, 47.5, 450, {.forwards=false}, true);
    chassis.moveToPoint(47.5, 47.5, 500, {.forwards = false, .maxSpeed = 50}, true);
    pros::delay(200);
    startClawIntake(127);
    clawListen(47.5, 47.5, 12.0f, 1000, 100);
    pros::delay(300);

    // Score third pin
    MclMain.setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]);
    chassis.turnToHeading(345, 300, {}, true);
    chassis.moveToPoint(47.5, 23.5, 1300, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(700);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    pros::delay(600);
    openClaw(150, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Grab fourth pin
    chassis.moveToPoint(56, 40, 900, {}, true);
    pros::delay(500);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw();
    chassis.turnToPoint(72.0, 16.0, 400, {.forwards = false}, true);
    chassis.moveToPoint(72.0, 16.0, 500, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(510);
    leftMotors.move(-127);
    rightMotors.move(0);
    pros::delay(100);
    openClaw(150, 127);
    startClawIntake(127);
    pros::delay(200);
    leftMotors.move(-10);
    rightMotors.move(-10);
    pros::delay(600);
    closeClaw(127);

    // Score fourth pin
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 400, {}, true);
    chassis.moveToPoint(47.5, -23.5, 900, {.forwards = false}, true);
    chassis.turnToHeading(180, 500, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE}, true);
    chassis.turnToPoint(47.5, -23.5, 500, {.forwards = false, .direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE}, true);
    pros::delay(200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.moveToPoint(47.5, -23.5, 1600, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(1000);
    setLift(800.0f);
}

void leftElims() {
    // Initialize
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose(57, 6.75, 90);

    closeClaw();
    MclMain.setObstacles(&leftAutonObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    MclMain.disableSens(BACK);
    
    // Toggle
    enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[THIRD_STACK]); // THIRD_STACK
    startClawIntake(80);  // start intaking the pin
    pros::delay(700);

    // Score first pin
    leftMotors.move(-15);
    rightMotors.move(-127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    pros::delay(1000);
    leftMotors.move(-30);
    rightMotors.move(-15);
    openClaw(150, 127);
    pros::delay(100);
    MclMain.setAllianceBaseScored(2, true);

    // Back up then grab second pin
    chassis.moveToPoint(39, 11, 450, {}, true);
    chassis.turnToPoint(23.5, 23.5, 350, {.forwards = false}, true);
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    chassis.moveToPoint(23.5, 23.5, 700, {.forwards = false, .maxSpeed = 50}, true);
    startClawIntake(127);
    pros::delay(200);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 12.0f, 1000, 100);
    pros::delay(500);

    // Score second pin
    MclMain.setPinAndCupDisability(3, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.turnToHeading(240, 400, {}, true);
    chassis.moveToPoint(47, 23.5, 500, {.forwards = false}, true);
    chassis.moveToPoint(47, 23.5, 600, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    pros::delay(500);
    openClaw(150, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Grab third pin
    chassis.moveToPoint(38, 38, 900, {}, true);
    openClaw(150, 127);
    chassis.turnToPoint(47.5, 47.5, 450, {.forwards=false}, true);
    chassis.moveToPoint(47.5, 47.5, 500, {.forwards = false, .maxSpeed = 50}, true);
    pros::delay(200);
    startClawIntake(127);
    clawListen(47.5, 47.5, 12.0f, 1000, 100);
    pros::delay(300);

    // Score third pin
    MclMain.setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]);
    chassis.turnToHeading(345, 300, {}, true);
    chassis.moveToPoint(47.5, 23.5, 1300, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(700);
    setLift(LIFT_HEIGHTS[FIRST_STACK]);
    pros::delay(600);
    openClaw(150, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Grab fourth pin
    chassis.moveToPoint(56, 40, 900, {}, true);
    pros::delay(500);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw();
    chassis.turnToPoint(72.0, 16.0, 400, {.forwards = false}, true);
    chassis.moveToPoint(72.0, 16.0, 500, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(510);
    leftMotors.move(-127);
    rightMotors.move(0);
    pros::delay(100);
    openClaw(150, 127);
    startClawIntake(127);
    pros::delay(200);
    leftMotors.move(-10);
    rightMotors.move(-10);
    pros::delay(600);
    closeClaw(127);

    // Score fourth pin
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 400, {}, true);
    chassis.turnToPoint(47.5, 23.5, 800, {.forwards = false}, true);
    setLift(LIFT_HEIGHTS[FOURTH_STACK]);
    chassis.moveToPoint(47.5, 23.5, 1200, {.forwards = false, .maxSpeed = 40}, true);
    pros::delay(1200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
}

void leftAWP() {
    // Initialize
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose(57, 6.75, 90);

    closeClaw();
    MclMain.setObstacles(&leftAutonObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    MclMain.disableSens(BACK);
    
    // Toggle
    enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[THIRD_STACK]); // THIRD_STACK
    startClawIntake(80);  // start intaking the pin
    pros::delay(700);

    // Score first pin
    leftMotors.move(-15);
    rightMotors.move(-127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    pros::delay(1000);
    leftMotors.move(-30);
    rightMotors.move(-15);
    openClaw(150, 127);
    pros::delay(100);
    MclMain.setAllianceBaseScored(2, true);

    // Back up then grab second pin
    chassis.moveToPoint(39, 11, 450, {}, true);
    chassis.turnToPoint(23.5, 23.5, 350, {.forwards = false}, true);
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    chassis.moveToPoint(23.5, 23.5, 700, {.forwards = false, .maxSpeed = 50}, true);
    startClawIntake(127);
    pros::delay(200);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 12.0f, 1000, 100);
    pros::delay(500);

    // Score second pin
    MclMain.setPinAndCupDisability(3, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.turnToHeading(240, 400, {}, true);
    chassis.moveToPoint(47, 23.5, 500, {.forwards = false}, true);
    chassis.moveToPoint(47, 23.5, 600, {.forwards = false, .maxSpeed = 60}, true);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    pros::delay(500);
    openClaw(150, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Grab third pin
    chassis.moveToPoint(38, 38, 900, {}, true);
    openClaw(150, 127);
    chassis.turnToPoint(47.5, 47.5, 450, {.forwards=false}, true);
    chassis.moveToPoint(47.5, 47.5, 500, {.forwards = false, .maxSpeed = 50}, true);
    pros::delay(200);
    startClawIntake(127);
    clawListen(47.5, 47.5, 12.0f, 1000, 100);
    pros::delay(300);

    // Score third pin
    MclMain.setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.turnToPoint(23.5, 47.5, 400, {.forwards = false}, true);
    chassis.moveToPoint(23.5, 47.5, 1100, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(600);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    pros::delay(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Grab fourth pin
    chassis.moveToPoint(47.5, 43.5, 700, {}, true);
    chassis.turnToPoint(56, 39, 800, {.forwards = false}, false);
    chassis.moveToPoint(56, 39, 800, {.forwards = false}, true);
    pros::delay(500);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    closeClaw();
    chassis.turnToPoint(72.0, 18.0, 400, {.forwards = false}, true);
    chassis.moveToPoint(72.0, 18.0, 500, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(510);
    leftMotors.move(-127);
    rightMotors.move(0);
    pros::delay(100);
    openClaw(150, 127);
    startClawIntake(127);
    pros::delay(200);
    leftMotors.move(-10);
    rightMotors.move(-10);
    pros::delay(600);
    closeClaw(127);

    // Score fourth pin
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 400, {}, true);
    chassis.moveToPoint(47.5, -23.5, 1000, {.forwards = false}, true);
    pros::delay(200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.moveToPoint(47.5, -23.5, 1600, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(500);
    setLift(800.0f);
}

void right5pin() {
    
}

void soloAWP() {
    // Initialize
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose(57, 6.75, 90);

    closeClaw();
    MclMain.setObstacles(&soloAWPObstacles, nullptr);
    startMcl(57, 6.75, 90, true, false, false, false);
    MclMain.disableSens(BACK);
    
    // Toggle
    enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[THIRD_STACK]); // THIRD_STACK
    startClawIntake(80);  // start intaking the pin
    pros::delay(700);

    // Score first pin
    leftMotors.move(-15);
    rightMotors.move(-127);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    // drop pin
    pros::delay(1000);
    leftMotors.move(-30);
    rightMotors.move(-15);
    openClaw(150, 127);
    pros::delay(100);
    MclMain.setAllianceBaseScored(2, true);

    // Back up then grab second pin
    chassis.moveToPoint(58.5, 5.5, 700, {}, true);
    pros::delay(500);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    chassis.turnToPoint(60.0, 15.0, 300, {.forwards = false}, true);
    chassis.moveToPoint(60.0, 15.0, 700, {.forwards = false, .maxSpeed = 60}, true);
    chassis.swingToHeading(270, lemlib::DriveSide::LEFT, 600, {.minSpeed = 60}, true);
    startClawIntake(127);
    pros::delay(300);
    closeClaw(127);
    pros::delay(300);
    moveForward(-5, 300, 127, 80, true);

    // Score second pin
    chassis.turnToPoint(47.5, -23.5, 400, {.forwards = false}, true);
    chassis.moveToPoint(47.5, -23.5, 800, {.forwards = false}, true);
    pros::delay(200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.moveToPoint(47.5, -23.5, 800, {.forwards = false, .maxSpeed = 50}, true);
    pros::delay(200);
    setLift(800.0f);
    pros::delay(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Back up then grab third pin
    chassis.moveToPoint(58.5, -5.5, 700, {}, true);
    pros::delay(500);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    chassis.turnToPoint(60.0, -15.0, 300, {.forwards = false}, true);
    chassis.moveToPoint(60.0, -15.0, 700, {.forwards = false, .maxSpeed = 60}, true);
    chassis.swingToHeading(270, lemlib::DriveSide::RIGHT, 600, {.minSpeed = 60}, true);
    startClawIntake(127);
    pros::delay(300);
    closeClaw(127);
    pros::delay(300);
    moveForward(-5, 300, 127, 80, true);

    // Score third pin
    moveForward(10, 500, 127, 1, true);
    pros::delay(200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.turnToPoint(47.5, 23.5, 400, {.forwards = false}, true);
    chassis.moveToPoint(47.5, 23.5, 800, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(200);
    setLift(800.0f);
    pros::delay(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Grab fourth pin
    chassis.moveToPoint(39, 11, 900, {}, true);
    chassis.turnToPoint(23.5, 23.5, 400, {.forwards = false}, true);
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);  // drop pin

    chassis.moveToPoint(23.5, 23.5, 700, {.forwards = false, .maxSpeed = 45}, true);
    startClawIntake(127);
    pros::delay(200);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 10.0f, 1000, 100);
    pros::delay(500);

    // Score fourth pin
    chassis.moveToPoint(-23.5, 47.5, 800, {.forwards = false}, true);
    pros::delay(200);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    chassis.moveToPoint(-23.5, 47.5, 800, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(200);
    setLift(800.0f);
    pros::delay(500);
    openClaw(130, 127);
    reverseClawIntake(20);
    pros::delay(100);

    // Toggle
    moveForward(5, 200, 127, 1, true);
    chassis.moveToPoint(0.0, 120.0, 1000, {}, true);

    // Grab fifth pin
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    chassis.moveToPoint(0.0, 23.5, 700, {.forwards = false}, true);
    clawListen(0.0, 23.5, 10.0f, 1000, 100);
    startClawIntake(127);
    chassis.moveToPoint(0.0, 23.5, 500, {.forwards = false, .maxSpeed = 45}, true);
    openClaw(150, 127);
    pros::delay(500);

    // Score fifth pin
    chassis.moveToPoint(0.0, 0.0, 800, {}, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]);
    pros::delay(800);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
}

void skills() {
    // Initialize
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.setPose(57, 6.75, 90);

    closeClaw();
    startMcl(57, 6.75, 90, true, false, false, false);
    
    // Toggle
    enableLiftPID = true;     // lift PID holds the target height
    setLift(LIFT_HEIGHTS[THIRD_STACK]*0.5f); // THIRD_STACK
    startClawIntake(80);  // start intaking the pin
    pros::delay(700);

    // Score first pin
    leftMotors.move(-15);
    rightMotors.move(-127);
    // chassis.moveToPoint(43, 23.5, 1000, {.forwards = false, .maxSpeed = 70, .minSpeed = 40}, true);
    pros::delay(550);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]*0.5f, 60);
    // drop pin
    pros::delay(450);
    leftMotors.move(-50);
    rightMotors.move(-30);
    pros::delay(750);
    openClaw(150, 127);
    reverseClawIntake(20);
    pros::delay(200);
    MclMain.setAllianceBaseScored(2, true);

    // Back up then grab second pin
    chassis.moveToPoint(37, 12, 900, {}, true);
    chassis.turnToPoint(23.5, 23.5, 500, {.forwards = false}, true);
    hardResetClaw();
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]*0.5f);  // drop pin

    chassis.moveToPoint(23.5, 23.5, 1100, {.forwards = false, .maxSpeed = 35}, true);
    startClawIntake(127);
    pros::delay(200);
    openClaw(150, 127);
    clawListen(23.5, 23.5, 11.0f, 1000, 100);
    pros::delay(900);

    // Score second pin
    MclMain.setPinAndCupDisability(3, true);
    setLift(LIFT_HEIGHTS[SECOND_STACK]*0.5f);
    chassis.turnToHeading(250, 500, {}, true);
    chassis.moveToPoint(47, 24, 1500, {.forwards = false, .maxSpeed = 60}, true);
    pros::delay(1200);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]*0.5f);
    pros::delay(500);
    openClaw(150, 127);
    reverseClawIntake(20);

    // Grab third pin
    chassis.moveToPoint(38, 38, 1400, {}, true);
    openClaw(150, 127);
    chassis.turnToPoint(47.5, 47.5, 500, {.forwards=false}, true);
    chassis.moveToPoint(47.5, 47.5, 900, {.forwards = false, .maxSpeed = 40}, true);
    pros::delay(200);
    startClawIntake(127);
    clawListen(47.5, 47.5, 11.0f, 1000, 100);
    pros::delay(700);

    // Score third pin
    MclMain.setPinAndCupDisability(2, true);
    setLift(LIFT_HEIGHTS[THIRD_STACK]*0.5f);
    chassis.turnToHeading(345, 500, {}, true);
    chassis.moveToPoint(48, 23.5, 1200, {.forwards = false, .maxSpeed = 50}, true);
    pros::delay(800);
    setLift(LIFT_HEIGHTS[FIRST_STACK]*0.5f);
    pros::delay(600);
    openClaw(130, 127);
    reverseClawIntake(20);
    pros::delay(300);

    // Grab & score fourth and fifth
    std::pair<LIFT_STAGES, LIFT_STAGES> lift_height_config_1[2] = {
        {LIFT_STAGES::THIRD_STACK, LIFT_STAGES::FIRST_STACK}, 
        {LIFT_STAGES::FOURTH_STACK, LIFT_STAGES::SECOND_STACK}
    };

    for (int i = 0; i < 2; i++) {
        auto heights = lift_height_config_1[i];
        
        chassis.moveToPoint(47.5, 58.5, 950, {}, true);
        pros::delay(300);
        setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
        chassis.turnToHeading(270, 450, {}, false);
        chassis.moveToPoint(65, 58.5, 800, {.forwards = false, .maxSpeed=60}, true);
        startClawIntake();
        pros::delay(600);
        closeClaw();
        pros::delay(200);
        
        chassis.moveToPoint(47.5, 58.5, 700, {}, true);
        pros::delay(200);
        setLift(LIFT_HEIGHTS[GRAB_HEIGHT]*0.5f);
        chassis.turnToHeading(0, 500, {}, true);
        chassis.moveToPoint(47.5, 23.5, 1600, {.forwards=false, .maxSpeed=50}, true);
        setLift(LIFT_HEIGHTS[heights.first]*0.5f);
        pros::delay(1200);
        setLift(LIFT_HEIGHTS[heights.second]*0.5f);
        pros::delay(300);
        openClaw(130, 127);
        reverseClawIntake(20);
        pros::delay(100);
    }

    // Start a new stack - Score 1 pin + 3 stacks
    std::pair<LIFT_STAGES, LIFT_STAGES> lift_height_config_2[4] = {
        {LIFT_STAGES::FIRST_STACK, LIFT_STAGES::IDLE_HEIGHT}, 
        {LIFT_STAGES::FIRST_STACK, LIFT_STAGES::IDLE_HEIGHT},
        {LIFT_STAGES::SECOND_STACK, LIFT_STAGES::IDLE_HEIGHT},
        {LIFT_STAGES::THIRD_STACK, LIFT_STAGES::FIRST_STACK}
    };

    for (int i = 0; i < 4; i++) {
        auto heights = lift_height_config_2[i];

        chassis.moveToPoint(47.5, 58.5, 900, {}, true);
        pros::delay(300);
        setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
        chassis.turnToHeading(270, 600, {}, false);
        chassis.moveToPoint(65, 58.5, 800, {.forwards = false, .maxSpeed=60}, true);
        startClawIntake();
        pros::delay(600);
        closeClaw();
        pros::delay(200);
        
        chassis.moveToPoint(50, 50, 700, {}, true);
        pros::delay(200);
        setLift(LIFT_HEIGHTS[GRAB_HEIGHT]*0.5f);
        chassis.turnToPoint(23.5, 47.5, 600, {.forwards=false}, true);
        setLift(LIFT_HEIGHTS[heights.first]*0.5f);
        chassis.moveToPoint(23.5, 47.5, 1300, {.forwards=false, .maxSpeed=50}, true);
        pros::delay(900);
        setLift(LIFT_HEIGHTS[heights.second]*0.5f);
        pros::delay(300);
        openClaw(130, 127);
        reverseClawIntake(20);
        pros::delay(100);
        MclMain.setAllianceBaseScored(3, true);
    }

    // Grab pin, toggle, then go to middle
    chassis.moveToPoint(47.5, 58.5, 1300, {.maxSpeed = 60}, true);
    pros::delay(500);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    chassis.turnToHeading(270, 800, {}, false);
    chassis.moveToPoint(65, 58.5, 1200, {.forwards = false, .maxSpeed=60}, true);
    startClawIntake();
    pros::delay(1000);
    closeClaw();
    pros::delay(200);

    MclMain.stopSyncing();
    chassis.moveToPoint(0, 58.5, 1800, {}, true);
    pros::delay(300);
    setLift(LIFT_HEIGHTS[GRAB_HEIGHT]*0.5f);
    chassis.turnToHeading(0, 600, {}, false);
    MclMain.startSyncing();
    moveForward(15, 1000, 60, 1, true);
    resetLift();
    pros::delay(1000);
    setLift((LIFT_HEIGHTS[THIRD_STACK] + 140.0f/7)*0.5f); // THIRD_STACK + 200 motor deg
    pros::delay(500);

    chassis.moveToPoint(12, 23.5, 1000, {.forwards = false}, true);
    chassis.moveToPoint(0, 0, 2000, {.forwards = false, .maxSpeed = 80}, true);
    pros::delay(500);
    setLift(LIFT_HEIGHTS[SECOND_STACK]*0.5f);
    pros::delay(1000);
    setLift(LIFT_HEIGHTS[IDLE_HEIGHT]);
    pros::delay(600);
    openClaw(130, 127);
    reverseClawIntake(20);
    pros::delay(100);
}