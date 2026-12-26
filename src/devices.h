#include "main.h"
#include "lemlib/api.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"

// ---------- Hardware ----------
pros::Controller master(pros::E_CONTROLLER_MASTER);

pros::MotorGroup left({-1, -2}, pros::MotorGearset::blue);
pros::MotorGroup right({3, 4}, pros::MotorGearset::blue);
pros::MotorGroup cascadeGroup2({12,-19}, pros::MotorGearset::green, pros::v5::MotorUnits::rotations); // Ratchet motor group
pros::MotorGroup cascadeGroup1({11, -20}, pros::MotorGearset::green, pros::v5::MotorUnits::rotations); // Cascade dedicated motor group
pros::adi::DigitalOut clawSolenoid1('A', false);
pros::adi::DigitalOut clawSolenoid2('C', true);
pros::Distance distanceSensor(5);
pros::Optical colourSensor (9);

class ScaledIMU : public pros::Imu {
public:
    ScaledIMU(int port, double scale)
        : pros::Imu(port), port(port), scale(scale) {}
    double get_rotation() const override {
        return pros::c::imu_get_rotation(port) * scale;
    }
private:
    int port;
    double scale;
};

ScaledIMU imu(10, 1.0052);
pros::Rotation vertical_rot(-8);

// ---------- LemLib config ----------
lemlib::Drivetrain drivetrain(&left, &right,
                              12,                          // track width (in), ~24 holes
                              lemlib::Omniwheel::NEW_325,
                              450,                         // drivetrain rpm (after gearing)
                              2);                          // horizontal drift (2 is fine for all-omni/traction mix)

// Vertical tracking wheel: set the offset to its distance from the robot's
// center of rotation, in inches. The sign depends on which side it's on (see the docs).
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_rot,
                                                2.0, 
                                                0);

// nullptr for vertical = use the drive motors' encoders
lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical 1
                            nullptr,                  // vertical 2
                            nullptr,                  // horizontal 1
                            nullptr,                  // horizontal 2
                            &imu);

// Starting PID values. These need tuning (see below).
lemlib::ControllerSettings lateral_controller(10,   // kP
                                              0,    // kI
                                              12,    // kD
                                              0,    // anti windup
                                              0,    // small error range (in)
                                              0,  // small error timeout (ms)
                                              0,    // large error range (in)
                                              0,  // large error timeout (ms)
                                              0);  // max accel (slew)

lemlib::ControllerSettings angular_controller(3,    // kP
                                              0,    // kI
                                              24,   // kD
                                              0,    // anti windup
                                              0,    // small error range (deg)
                                              0,  // small error timeout (ms)
                                              0,    // large error range (deg)
                                              0,  // large error timeout (ms)
                                              0);   // max accel (slew)

lemlib::ExpoDriveCurve throttle_curve(3, 10, 1.019);  // deadband, min output, expo gain
lemlib::ExpoDriveCurve steer_curve(3, 10, 1.019);

lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller,
                        sensors, &throttle_curve, &steer_curve);
