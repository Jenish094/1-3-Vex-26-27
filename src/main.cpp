#include "main.h"
#include "dash/api.h"
#include "functions.h"
#include <optional>

extern const lv_img_dsc_t Logo_41103C_Blue;
extern const lv_img_dsc_t Logo_41103C_Neutral;
extern const lv_img_dsc_t Logo_41103C_Red;
// extern const lv_img_dsc_t Logo_41103C_Chinese;

rd::Image* white = nullptr;
rd::Image* blue = nullptr;
rd::Image* red = nullptr;
rd::Image* chinese = nullptr;

void initialize(void) {
        pros::delay(300);
                // pros::screen::erase();
        white = new rd::Image(&Logo_41103C_Neutral, "WhiteLogo");
        blue = new rd::Image(&Logo_41103C_Blue, "BlueLogo");
        red = new rd::Image(&Logo_41103C_Red, "RedLogo");
        // chinese = new rd::Image(&Logo_41103C_Chinese, "ChineseLogo");
        devices.init();
        controlsInit();

        autonSelector = new rd::Selector("autonselect", {});
        autonSelector->focus();
        initControllerStatusTask();
}

void disabled(void) {}

void competition_initialize(void) {}

void autonomous(void) {
        auto selectedAuton = autonSelector ? autonSelector->get_auton() : std::nullopt;
        if (!selectedAuton) {
                return;
        }

        selectedAuton->action();

}

void opcontrol(void) {
        isAuton = false;
        controlsInit();
        while (true) {
                runDriverControls();
                pros::delay(20);
        }
}