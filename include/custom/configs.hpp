#pragma once

#include "lemlib/chassis/chassis.hpp" // IWYU pragma: keep
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp" // IWYU pragma: keep
#include "pros/distance.hpp" // IWYU pragma: keep
#include "pros/imu.hpp" // IWYU pragma: keep
#include "pros/misc.hpp" // IWYU pragma: keep
#include "pros/motor_group.hpp" // IWYU pragma: keep
#include "pros/motors.hpp"   // IWYU pragma: keep
#include "pros/optical.hpp"     // IWYU pragma: keep
#include "pros/rotation.hpp" // IWYU pragma: keep
#include <cmath>
#include <numbers>

#include "custom/RclTracking.hpp"
#include "custom/MclTracking.hpp"

#include <cmath>

class ScaledIMU : public pros::Imu {
private:
    double scale_factor;

public:
    // Constructor: Passes the port to the base pros::Imu class and calculates the scale factor
    ScaledIMU(uint8_t port, double expected_rotation = 360.0, double actual_reading = 360.0) 
        : pros::Imu(port) {
        scale_factor = expected_rotation / actual_reading; 
    }

    // "Override" the rotation method to return the scaled continuous rotation
    double get_rotation() const override {
        double raw_rotation = pros::Imu::get_rotation();
        
        // Check for PROS error return (usually INFINITY for doubles)
        if (std::isinf(raw_rotation)) {
            return raw_rotation; 
        }
        
        return raw_rotation * scale_factor;
    }

    // "Override" the heading method to return a bounded 0-360 degree value
    double get_heading() const override {
        double scaled_rotation = this->get_rotation();
        
        if (std::isinf(scaled_rotation)) {
            return scaled_rotation;
        }

        // Mathematically bound the scaled rotation to 0-360
        double heading = std::fmod(scaled_rotation, 360.0);
        if (heading < 0) {
            heading += 360.0;
        }
        
        return heading;
    }
};

const int tempPort = 21;

// Alliance Color
enum class alliance_color { RED, BLUE, NONE };
inline alliance_color allianceColor = alliance_color::BLUE;

// Controller
inline pros::Controller controller(pros::E_CONTROLLER_MASTER);
inline pros::Controller partner_controller(pros::E_CONTROLLER_PARTNER);

// Motors
inline pros::MotorGroup leftMotors({-15, -14, -13}, pros::MotorGearset::blue);
inline pros::MotorGroup rightMotors({8, 7, 10}, pros::MotorGearset::blue);
inline pros::MotorGroup liftMotors({-19, 20}, pros::MotorGearset::green); 
inline pros::Motor liftMotor19(-19, pros::MotorGearset::green);
inline pros::Motor liftMotor20(20, pros::MotorGearset::green);
inline pros::Motor toggleMotor(17, pros::MotorGearset::green);
inline pros::Motor clawMotor(18, pros::MotorGearset::green);
inline lemlib::PID liftPID(1.2f, 0.0f, 0.5f);

// Pneumatics
inline lemlib::Drivetrain drivetrain(&leftMotors,
                              &rightMotors,
                              9.756963f,
                              2.75f,
                              450,
                              2
);

// IMU
inline ScaledIMU imu(6, 360.0f, 354.343f); // Adjust actual_reading based on your IMU's behavior

// Odometry
inline pros::Rotation vertRotation(-9);
inline lemlib::TrackingWheel vertPod(&vertRotation, 2.75f, 0.18000f);

inline lemlib::OdomSensors sensors( &vertPod,
                                    nullptr,
                                    nullptr,
                                    nullptr,
                                    &imu
);

// Lateral PID controller
inline lemlib::ControllerSettings lateral_controller(
                                              10.0f, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              20.0f, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// Angular PID controller
inline lemlib::ControllerSettings angular_controller(3.0f, // proportional gain (kP)
                                            0, // integral gain (kI)
                                              19.5f, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in degrees
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in degrees
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// Throttle curve   
inline lemlib::ExpoDriveCurve throttle_curve(
    15,    // deadband
    20,    // minOutput
    1.05f   // curve
);

// Steer curve
inline lemlib::ExpoDriveCurve steer_curve(
    10,    // deadband
    30,    // minOutput
    1.3f    // curve
);


// Chassis
inline lemlib::Chassis chassis( drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

// Distance
enum DISTSENSORS {FRONT, BACK, LEFT, RIGHT, FRONT_LEFT, FRONT_RIGHT, BACK_LEFT, BACK_RIGHT};
// No distance sensors mounted right now -> all on tempPort. Real ports in comments.
inline bool distanceSensorsEnabled = true;  // set true once distance sensors are mounted
inline pros::Distance front_dist(2);
inline pros::Distance back_dist(21);
inline pros::Distance left_dist(3);
inline pros::Distance right_dist(5);
inline pros::Distance fl_dist(tempPort);
inline pros::Distance fr_dist(tempPort);
inline pros::Distance bl_dist(4);
inline pros::Distance br_dist(11);

inline std::array<pros::Distance*, 8> DISTANCE_COLLECTION = {&front_dist, &back_dist, &left_dist, &right_dist, &fl_dist, &fr_dist, &bl_dist, &br_dist};

// Rcl setup
/*
front
5.353036 forward, 2.838118 right, 8.917723 tall

front-right
4.928585 forward, 4.699951 right, 8.917723 tall, diagonal

right
2.664728 forward, 4.577603 right, 5.223285 tall

back-right
1.291303 backwards, 5.890734 right, 5.201319 tall, diagonal

back
3.081175 backwards, 3.934619 left, 5.426052 tall

back-left
1.291303 backwards, 5.890734 left, 5.201319 tall. diagonal

left
2.664728 forward, 4.577603 left, 5.223285 tall

front-left
4.928585 forward, 4.699951 left, 8.917723 tall, diagonal 
*/
inline RclSensor front_rcl(&front_dist, 2.838118f, 5.353036f, 0.0f, 15.0f);
inline RclSensor back_rcl(&back_dist, -3.934619f, -3.081175f, 180.0f, 15.0f);
inline RclSensor left_rcl(&left_dist, -4.577603f, 2.664728f, 270.0f, 15.0f);
inline RclSensor right_rcl(&right_dist, 4.577603f, 2.664728f, 90.0f, 15.0f);
inline RclSensor fl_rcl(&fl_dist, -4.699951f, 4.928585f, 315.0f, 15.0f);
inline RclSensor fr_rcl(&fr_dist, 4.699951f, 4.928585f, 45.0f, 15.0f);
inline RclSensor bl_rcl(&bl_dist, -5.890734f, -1.291303f, 225.0f, 15.0f);
inline RclSensor br_rcl(&br_dist, 5.890734f, -1.291303f, 135.0f, 15.0f);

inline RclTracking RclMain(&chassis, 1, false, 0.5f, 4.0f, 200.0f, 6.0f, 50);
inline MclTracking MclMain(&chassis, &drivetrain, DISTANCE_COLLECTION, {&vertRotation, 2.75f, 0.18000f}, {nullptr, 0, 0}, 0, 0, 0, true);

enum MCL_Log_Format {DISABLED, SDCARD, SCREEN};
inline MCL_Log_Format mclLogType = SDCARD;
inline std::ofstream* mclLog = nullptr;
inline Timer mclLogTimer(100000000.0f);

// RCL obstacles
inline Circle_Obstacle neutral_base1(0.0, 0.0, 4.0);
inline Circle_Obstacle neutral_base2(-47.0, 23.5, 4.0);
inline Circle_Obstacle neutral_base3(-23.5, 47.0, 4.0);
inline Circle_Obstacle neutral_base4(47.0, -23.5, 4.0);
inline Circle_Obstacle neutral_base5(23.5, -47.0, 4.0);

inline Circle_Obstacle alliance_base1(23.5, 47.0, 4.0);
inline Circle_Obstacle alliance_base2(47.0, 23.5, 4.0);
inline Circle_Obstacle alliance_base3(-23.5, -47.0, 4.0);
inline Circle_Obstacle alliance_base4(-47.0, -23.5, 4.0);

// Match loaders: 4" boxes on the left and right walls, same as match_loaders in MclTracking.hpp.
// Radius leaves the same 1.5" margin past the flat sides as the base circles.
inline Circle_Obstacle match_loader1(68.5, 58.75, 3.5);    // top right
inline Circle_Obstacle match_loader2(-68.5, 58.75, 3.5);   // top left
inline Circle_Obstacle match_loader3(-68.5, -58.75, 3.5);  // bottom left
inline Circle_Obstacle match_loader4(68.5, -58.75, 3.5);   // bottom right

inline std::vector<Line_> leftAutonObstacles = {
    {{-72.0, 72.0}, {30.0, -30.0}},
    {{30.0, 30.0}, {-72.0, -72.0}},
    {{30.0, -30.0}, {30.0, -72.0}},
    {{30.0, 30.0}, {30.0, 72.0}},
    {{-72.0, 72.0}, {30.0, 72.0}},
    {{-72.0, 72.0}, {-72.0, -72.0}},
    {{-72.0, -72.0}, {30.0, -72.0}}
};

inline std::vector<Line_> rightAutonObstacles = {
    {{-72.0, -72.0}, {30.0, 30.0}},
    {{30.0, 30.0}, {72.0, 30.0}},
    {{-72.0, 30.0}, {-30.0, 30.0}},
    {{-30.0, 30.0}, {72.0, -72.0}},
    {{-72.0, 30.0}, {-72.0, -72.0}},
    {{-72.0, -72.0}, {72.0, -72.0}},
    {{72.0, 30.0}, {72.0, -72.0}}
};

inline std::vector<Line_> soloAWPObstacles = {
    {{-72.0f, 72.0f}, {-72.0f, -72.0f}},
    {{-72.0f, -72.0f}, {72.0f, -72.0f}},
    {{72.0f, -72.0f}, {-72.0f, 72.0f}},
    {{-72.0f, 72.0f}, {-23.5f, 72.0f}},
    {{-23.5f, 72.0f}, {-23.5f, 23.5f}}
};


// Disable Line
// inline Line_Obstacle disableLine(-72.0, 72.0, 72.0, -72.0);
