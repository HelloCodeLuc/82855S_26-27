#include "main.h"
#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.h"
#include "devices.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/motors.h"

void close_gripper() {
    clawSolenoid1.set_value(false);
	clawSolenoid2.set_value(true);
}

void open_gripper() {
    clawSolenoid1.set_value(true);
	clawSolenoid2.set_value(false);
}

void auton() {

    close_gripper();
    chassis.setPose(0, 0, 0);

    // toggle here
    cascadeGroup2.move(-127);
    pros::delay(500);
    cascadeGroup2.move(0);

    cascadeGroup1.move_relative(10, 127);
    cascadeGroup2.move_absolute(10, 127);

    chassis.moveToPoint(0, 10, 2000);
    chassis.waitUntilDone();
    open_gripper();
}

ASSET(path1_txt);
ASSET(path2_txt);
ASSET(path3_txt);
ASSET(path4_txt);
ASSET(path5_txt);
ASSET(path6_txt);

/**
* A callback function for LLEMU's center button.
*
* When this callback is fired, it will toggle line 2 of the LCD text between
* "I was pressed!" and nothing.
*/
void on_center_button() {
static bool pressed = false;
pressed = !pressed;
if (pressed) {
pros::lcd::set_text(2, "I was pressed!");
} else {
pros::lcd::clear_line(2);
}
}

/**
* Runs initialization code. This occurs as soon as the program is started.
*
* All other competition modes are blocked by initialize; it is recommended
* to keep execution time for this mode under a few seconds.
*/
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Hello PROS User!");
	master.rumble("..");
	chassis.calibrate();
	master.rumble("...");
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
	pros::lcd::register_btn1_cb(on_center_button);
	close_gripper();
}

/**
* Runs while the robot is in the disabled state of Field Management System or
* the VEX Competition Switch, following either autonomous or opcontrol. When
* the robot is enabled, this task will exit.
*/
void disabled() {}

/**
* Runs after initialize(), and before autonomous when connected to the Field
* Management System or the VEX Competition Switch. This is intended for
* competition-specific initialization routines, such as an autonomous selector
* on the LCD.
*
* This task will exit when the robot is enabled and autonomous or opcontrol
* starts.
*/
void competition_initialize() {}

/**
* Runs the user autonomous code. This function will be started in its own task
* with the default priority and stack size whenever the robot is enabled via
* the Field Management System or the VEX Competition Switch in the autonomous
* mode. Alternatively, this function may be called in initialize or opcontrol
* for non-competition testing purposes.
*
* If the robot is disabled or communications is lost, the autonomous task
* will be stopped. Re-enabling the robot will restart the task, not re-start it
* from where it left off.
*/
void autonomous() {
	chassis.setPose(0, 0, 0);
	
	cascadeGroup2.move_relative(-1.5, 120);
	pros::delay(1100);

	//drive to pin 1
	chassis.moveToPoint((0), (5), 1000, { .minSpeed = 80});
	// chassis.waitUntilDone();
	// chassis.turnToHeading(90, 500);
	chassis.waitUntilDone();
	
	// // IMU scaling reading
	// pros::lcd::print(3, "end: %f", chassis.getPose().theta);
	// pros::delay(500);
	// pros::lcd::print(4, "settled: %f", chassis.getPose().theta);
	
	//continue driving to pin 1
	cascadeGroup1.move_relative(0.6,200);
	cascadeGroup2.move_relative(0.6, 200);
	// chassis.moveToPoint((12), (16), 1500, {.minSpeed = 50, .earlyExitRange = 2});
	// chassis.moveToPoint((16), (16), 600, {.maxSpeed = 20});
	chassis.moveToPose((20), (16), (90), 2000, {.minSpeed = 60});
	chassis.waitUntilDone();
	pros::delay(100);

	//score pin 1
	cascadeGroup1.move_relative(-.4, 100);
	cascadeGroup2.move_relative(-.4, 100);
	pros::delay(300);
	open_gripper();

	//move to stack 1
	chassis.moveToPoint((10), (18), 600, {.forwards = false});
	chassis.waitUntilDone();
	cascadeGroup1.move_relative(-.2, 100);
	cascadeGroup2.move_relative(-.2, 100);
	chassis.turnToPoint((22), (31.5), 600, {.minSpeed = 40, .earlyExitRange = 10});
	chassis.moveToPoint((19.3), (31.3), 1000, {.maxSpeed = 60});	
	chassis.waitUntilDone();
	pros::delay(200);
	close_gripper();
	
	//score stack 1
	cascadeGroup1.move_relative(0.8, 200);
	cascadeGroup2.move_relative(0.8, 200);
	chassis.turnToHeading(120, 600, { .maxSpeed = 80, .minSpeed = 40, .earlyExitRange = 10});
	chassis.moveToPose((24.5), (19), 180, 1000, {.maxSpeed = 80});
	chassis.waitUntilDone();
	cascadeGroup1.move_relative(-.5, 100);
	cascadeGroup2.move_relative(-.5, 100);
	pros::delay(200);
	open_gripper();

	//move to stack 2
	chassis.moveToPoint((24), (34), 800, { .forwards = false, .minSpeed = 50, .earlyExitRange = 1});
	cascadeGroup1.move_relative(-.3, 100);
	cascadeGroup2.move_relative(-.3, 100);
	chassis.moveToPoint((39.5), (22), 1200, {.maxSpeed = 80});
	chassis.waitUntilDone();
	pros::delay(200);
	close_gripper();
	pros::delay(200);

	//score stack 2
	cascadeGroup1.move_relative(1.2,200);
	cascadeGroup2.move_relative(1.2, 200);
	chassis.turnToHeading(300, 800, {.minSpeed = 40, .earlyExitRange = 10});
	chassis.moveToPoint( (28), (16), 1200);
	chassis.waitUntilDone();
	pros::delay(500);
	cascadeGroup1.move_relative(-0.6, 100);
	cascadeGroup2.move_relative(-0.6, 100);
	pros::delay(300);
	open_gripper();

}

/**
* Runs the operator control code. This function will be started in its own task
* with the default priority and stack size whenever the robot is enabled via
* the Field Management System or the VEX Competition Switch in the operator
* control mode.
*
* If no competition control is connected, this function will run immediately
* following initialize().
*
* If the robot is disabled or communications is lost, the
* operator control task will be stopped. Re-enabling the robot will restart the
* task, not resume it from where it left off.
*/

void opcontrol() {


pros::Controller master(pros::E_CONTROLLER_MASTER);
chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
cascadeGroup1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
cascadeGroup2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
pros::lcd::print(0, "IMU: %.2f", imu.get_rotation());
bool piston_extended1 = true;
bool piston_extended2 = false;


while(true){
	
	int mLeft = (1*master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) + (0.7*master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
	int mRight = (1*master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) - (0.7*master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));

	left.move(mLeft);
	right.move(mRight);

	// int bumper1L = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
	// int bumper2L = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
	// int bumper1R = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
	// int bumper2R = master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);


	if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) && master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){ //Edge case if both toggle and up lift are pressed
		cascadeGroup1.move(127);
		cascadeGroup2.move(-80);
	}
	else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) ){
		cascadeGroup1.move(127);
		cascadeGroup2.move(127);
	}
	else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)){
		cascadeGroup1.move(-70);
		cascadeGroup2.move(-65);
	}
	else if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)){
		cascadeGroup2.move(-127);
		cascadeGroup1.move(30);
		//Blue cycle
		// double hue = colourSensor.get_hue();

		// if (colourSensor.get_proximity() > 150 &&      // something is in front of the sensor
		// colourSensor.get_saturation() > 0.5 &&     // a strong colour, not white/grey
		// hue > 190 && hue < 240) {                  // blue hue
		// 	cascadeGroup2.move(0);// it's blue
		// }
		// else{
		// 	cascadeGroup2.move(-127);
		// 	cascadeGroup1.move(30);
		// }
	}
	else{
		cascadeGroup1.move(10);
		cascadeGroup2.move(10);
	}


	if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
    piston_extended1 = !piston_extended1;     // flip on each new press
	clawSolenoid1.set_value(piston_extended1);
	piston_extended2 = !piston_extended2;
	clawSolenoid2.set_value(piston_extended2);

	}
	pros::delay(25);
}


}

