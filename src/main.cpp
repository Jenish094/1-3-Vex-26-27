#include "main.h"
#include "movetopoint.hpp"
#include "dash/api.h"
#include "auto.h"
#include "functions.h"
#include <iostream>

extern const lv_img_dsc_t Logo_41103C_Blue;
extern const lv_img_dsc_t Logo_41103C_Neutral;
extern const lv_img_dsc_t Logo_41103C_Red;
// extern const lv_img_dsc_t Logo_41103C_Chinese;

rd::Image* white = nullptr;
rd::Image* blue = nullptr;
rd::Image* red = nullptr;
rd::Image* chinese = nullptr;
rd::Selector* autonSelector = nullptr;


void initialize(void) {
        pros::delay(300);
                // pros::screen::erase();
        white = new rd::Image(&Logo_41103C_Neutral, "WhiteLogo");
        blue = new rd::Image(&Logo_41103C_Blue, "BlueLogo");
        red = new rd::Image(&Logo_41103C_Red, "RedLogo");
        // chinese = new rd::Image(&Logo_41103C_Chinese, "ChineseLogo");
        devices.init();
        startMotorTemperatureMonitor();
        initializeRecorderTask();
        odomReset();  // Reset drivetrain odometry to the origin.
        controlsInit();

        autonSelector = new rd::Selector("autonselect", {
        {"toggle_auton", auton::toggle_auton},
        {"toggle_noodom", auton::toggle_noodom},
        {"20_point_left", auton::twenty_point_left},
        {"20_point_right", auton::twenty_point_right},
        {"20_point_left_noodom", auton::twenty_point_left_noodom},
        {"20_point_right_noodom", auton::twenty_point_right_noodom},
        // {"Middle Pin Left", auton::middle_pin_left},
        // {"Middle Pin Right", auton::middle_pin_right},
        {"30_point_left", auton::thirty_point_left},
        {"30_point_right", auton::thirty_point_right},
        {"40_point_left", auton::forty_point_left},
        {"40_point_right", auton::forty_point_right},
        {"90 Degree Turn Test", auton::turn_test},
        {"Skills Routine", auton::skills_routine},
        {"Recorded Routine", auton::recorded_routine},
        {"No Drive", auton::nodrive},
    });
        autonSelector->focus();
}

void disabled(void) {
        recorder::stop();
        if (devices.Motors.MOTOR_SCORE_ROLL.motor) {
                devices.Motors.MOTOR_SCORE_ROLL.motor->set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
                devices.Motors.MOTOR_SCORE_ROLL.brake();
        }
}

void competition_initialize(void) {}

void autonomous(void) {
        recorder::stop();
        auto selectedAuton = autonSelector->get_auton();
        if (!selectedAuton) {
                return;
        }

        AUTON_REVERSED = false;
        selectedAuton->action();

}

void opcontrol(void) {
        isAuton = false;
        controlsInit();
        functionsInit();
        while (true) {
                runDriverControls();
                updateCascadeAutomation();
                pros::delay(20);
        }
}