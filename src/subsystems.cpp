#include "main.h" 
#include "lemlib/api.hpp"
#include "config.h"
bool driver_intake_override=false;
bool loader_up=true;
bool wing_up=false;
bool lift_up=false;
bool hood_up=false;
double lever_target = 530;
double lever_speed = 100;
std::string lever_state = "default";
void lever_control(){
    while(true){
        if(lever_state == "default"){
            lever.move_velocity(0);
            if(lever.get_position() > 100){
                lever_state = "revert";
            }
        }
        else if(lever_state == "revert"){
            driver_intake_override=true;
            lever.move_velocity(-50);
            intake.move_velocity(-200);
            pros::delay(67);
            while(lever.get_position() > 15){
                intake.move_velocity(-200);
                lever.move_velocity(-50);
                pros::delay(10);
            }
            driver_intake_override=false;
            lever_state = "default";
            intake.move_velocity(600);
        }
        else if(lever_state == "yeet"){
            double time = pros::millis();
            double delta_time = 0;
            hood.set_value(true);
            hood_up=true;
            driver_intake_override=true;
            lever.move_velocity(lever_speed);
            intake.move_velocity(600);
            pros::delay(67);
            while(lever.get_position()<lever_target&&lever_state=="yeet"&&delta_time<1500){
                delta_time=pros::millis()-time;
                intake.move_velocity(600);
                lever.move_voltage(lever_speed*120);
                pros::delay(20);
            }
            pros::delay(200);
            lever_state = "revert";
            driver_intake_override=false;
            lever_target = 530;
            lever_speed = 100;
        }
        pros::delay(20);
    }
}
void set_lever_state(std::string state, double target = 530, double speed = 100){
    lever_target = target;
    lever_speed = speed;
    lever_state = state;
}
std::string get_lever_state(){
    return lever_state;
}
void intake_anti_jam(){

}
void toggle_loader(){loader_up = !loader_up; loader.set_value(loader_up);}
void toggle_wing(){wing_up = !wing_up; wing.set_value(wing_up);}
void toggle_lift(){lift_up = !lift_up; lift.set_value(lift_up);}
void toggle_hood(){hood_up = !hood_up; hood.set_value(hood_up);}
void update_toggles(){
    loader.set_value(loader_up);
    wing.set_value(wing_up);
    lift.set_value(lift_up);
    hood.set_value(hood_up);
}