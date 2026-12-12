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
pros::Distance distanceSensor(10);
pros::Optical colourSensor (13);

pros::Imu imu(10);
pros::Rotation horizontal_rot(6);

// ---------- LemLib config ----------
lemlib::Drivetrain drivetrain(&left, &right,
                              12,                          // track width (in), ~30 holes
                              lemlib::Omniwheel::NEW_325,  // CHANGE to your wheel
                              450,                         // drivetrain rpm (after gearing)
                              2);                          // horizontal drift (2 is fine for all-omni/traction mix)

// Horizontal tracking wheel: set the offset to its distance from the robot's
// center of rotation, in inches. The sign depends on which side it's on (see the docs).
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rot,
                                                2.0, // CHANGE to your tracking wheel
                                                0);                      // CHANGE offset (in)

// nullptr for vertical = use the drive motors' encoders
lemlib::OdomSensors sensors(nullptr, nullptr,
                            &horizontal_tracking_wheel, nullptr,
                            &imu);

// Starting PID values. These need tuning (see below).
lemlib::ControllerSettings lateral_controller(10,   // kP
                                              0,    // kI
                                              3,    // kD
                                              3,    // anti windup
                                              1,    // small error range (in)
                                              100,  // small error timeout (ms)
                                              3,    // large error range (in)
                                              500,  // large error timeout (ms)
                                              20);  // max accel (slew)

lemlib::ControllerSettings angular_controller(2,    // kP
                                              0,    // kI
                                              10,   // kD
                                              3,    // anti windup
                                              1,    // small error range (deg)
                                              100,  // small error timeout (ms)
                                              3,    // large error range (deg)
                                              500,  // large error timeout (ms)
                                              0);   // max accel (slew)

lemlib::ExpoDriveCurve throttle_curve(3, 10, 1.019);  // deadband, min output, expo gain
lemlib::ExpoDriveCurve steer_curve(3, 10, 1.019);

lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller,
                        sensors, &throttle_curve, &steer_curve);
