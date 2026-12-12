// #include "devices.h"
// #include "lemlib/api.hpp" // IWYU pragma: keep

// void close_gripper() {
//     clawSolenoid1.set_value(true);
// 	clawSolenoid2.set_value(false);
// }

// void open_gripper() {
//     clawSolenoid1.set_value(false);
// 	clawSolenoid2.set_value(true);
// }

// void auton() {

//     close_gripper();
//     chassis.setPose(-60, -11.5, 132);

//     // toggle here
//     cascadeGroup2.move(-127);
//     pros::delay(500);
//     cascadeGroup2.move(0);

//     cascadeGroup1.move_absolute(200, 127);
//     cascadeGroup2.move_absolute(200, 127);

//     chassis.moveToPoint(-50, -20, 2000);
//     chassis.waitUntilDone();
//     open_gripper();
// }