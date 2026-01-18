#include "main.h" // IWYU pragma: keep
#include "lemlib/api.hpp"
#include "config.h"
#include "autons.h"
#include "subsystems.h"
#include "mcl.hpp"
// initialize function. Runs on program startup
int auton_select = 1;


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
void print_brain(){
	while(true){
		pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
		pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
		pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
		pros::lcd::print(4, "%f", lever.get_position());
		pros::lcd::print(5, "%d", auton_select);	
		pros::delay(100);
	}
}
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    // print position to brain screen
	pros::Task lever_control_task(lever_control);
	pros::Task print_brain_task(print_brain);
	// startMCL(chassis);
}
void opcontrol() {
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	// drive with arcade controls
	while (true) {
		double forward = master.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
		double turn = master.get_analog(E_CONTROLLER_ANALOG_RIGHT_X);
		chassis.arcade(forward, turn);
		if(!driver_intake_override)intake.move_velocity(0);
		if(master.get_digital(E_CONTROLLER_DIGITAL_R1)){
			intake.move_velocity(600);
			if(hood_up){
				hood.set_value(false);
			}
		}
		if(master.get_digital(E_CONTROLLER_DIGITAL_R2)){
			intake.move_velocity(-600);
			if(master.get_digital(E_CONTROLLER_DIGITAL_B)){
				intake.move_velocity(-200);
			}
		}
		if(master.get_digital_new_press(E_CONTROLLER_DIGITAL_L1)) set_lever_state("yeet");
		if(master.get_digital_new_press(E_CONTROLLER_DIGITAL_UP)) set_lever_state("yeet", 560, 32);
		if(master.get_digital_new_press(E_CONTROLLER_DIGITAL_L2)) toggle_wing();
		if(master.get_digital_new_press(E_CONTROLLER_DIGITAL_Y)) toggle_loader();
		if(master.get_digital_new_press(E_CONTROLLER_DIGITAL_A)) toggle_lift(); 
		if(master.get_digital_new_press(E_CONTROLLER_DIGITAL_DOWN)) set_lever_state("revert");
		if(master.get_digital_new_press(E_CONTROLLER_DIGITAL_X)){
		if(master.get_digital(E_CONTROLLER_DIGITAL_LEFT)&&master.get_digital(E_CONTROLLER_DIGITAL_RIGHT)){
			autonomous();
		}
	}
		pros::delay(20);
	}
}