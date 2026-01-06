#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "config.h" // IWYU pragma: keep
#include "autons.h" // IWYU pragma: keep
// initialize function. Runs on program startup
int auton_select = 0;


void autonomous(){
	switch(auton_select){
		case 0: left_red(); break;
		case 1: right_red(); break;
		case 2: left_blue(); break;
		case 3: right_blue(); break;
		case 4: sawp(); break;
		case 5: skills(); break;
	}
}
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // delay to save resources
            pros::delay(20);
        }
    });
}
void opcontrol() {
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	// drive with arcade controls
	while (true) {
		double forward = master.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
		double turn = master.get_analog(E_CONTROLLER_ANALOG_RIGHT_X);
		chassis.arcade(forward, turn);
		pros::delay(20);
	}
}