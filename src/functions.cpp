#include "functions.h"
#include "robot_hardware.hpp"

#include <array>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <utility>

rd::Selector* autonSelector = nullptr;

namespace {
std::unique_ptr<pros::Task> controllerStatusTask;

std::string screenLine(std::string text) {
    if (text.size() > 18) {
        text.resize(18);
    } else {
        text.append(18 - text.size(), ' ');
    }
    return text;
}

void controller_status_task() {
    const std::array<std::pair<MWrap*, const char*>, 10> monitored_motors = {{
        {&devices.Motors.LEFT_FRONT, "LF"},
        {&devices.Motors.LEFT_MIDDLE, "LM"},
        {&devices.Motors.LEFT_REAR, "LR"},
        {&devices.Motors.RIGHT_FRONT, "RF"},
        {&devices.Motors.RIGHT_MIDDLE, "RM"},
        {&devices.Motors.RIGHT_REAR, "RR"},
        {&devices.Motors.LIFT_LEFT, "LiftL"},
        {&devices.Motors.LIFT_RIGHT, "LiftR"},
        {&devices.Motors.TOGGLE_LEFT, "TogL"},
        {&devices.Motors.TOGGLE_RIGHT, "TogR"},
    }};

    bool was_overheating = false;
    bool has_displayed_temperature_status = false;

    while (true) {
        if (!devices.PRIMARY_CONTROLLER) {
            pros::delay(200);
            continue;
        }

        const char* hottest_motor = nullptr;
        double hottest_temperature = 0.0;
        for (const auto& entry : monitored_motors) {
            if (!entry.first->motor) {
                continue;
            }
            const double temperature = entry.first->motor->get_temperature();
            if (temperature == PROS_ERR_F) {
                continue;
            }
            if (temperature >= 55.0 && temperature > hottest_temperature) {
                hottest_temperature = temperature;
                hottest_motor = entry.second;
            }
        }

        const bool overheating = hottest_motor != nullptr;
        if (overheating) {
            char message[32];
            std::snprintf(message, sizeof(message), "HOT: %s %.1fC",
                          hottest_motor, hottest_temperature);
            const std::string line = screenLine(message);
            devices.PRIMARY_CONTROLLER->print(0, 0, "%s", line.c_str());
            pros::delay(55);
            devices.PRIMARY_CONTROLLER->rumble("- -");
            pros::delay(55);
            has_displayed_temperature_status = true;
        } else if (was_overheating || !has_displayed_temperature_status) {
            const std::string line = screenLine("Temps Normal");
            devices.PRIMARY_CONTROLLER->print(0, 0, "%s", line.c_str());
            pros::delay(55);
            has_displayed_temperature_status = true;
        }
        was_overheating = overheating;

        const double battery_capacity = pros::battery::get_capacity();
        if (battery_capacity != PROS_ERR_F) {
            char message[32];
            std::snprintf(message, sizeof(message), "Batt: %.0f%%", battery_capacity);
            const std::string line = screenLine(message);
            devices.PRIMARY_CONTROLLER->print(1, 0, "%s", line.c_str());
            pros::delay(55);
        }

        const auto selected_auton = autonSelector ? autonSelector->get_auton() : std::nullopt;
        const std::string auton_name = selected_auton ? selected_auton->name : "None";
        const std::string auton_line = screenLine("Auto: " + auton_name);
        devices.PRIMARY_CONTROLLER->print(2, 0, "%s", auton_line.c_str());
        pros::delay(55);

        pros::delay(2000);
    }
}
}

void initControllerStatusTask() {
    controllerStatusTask = std::make_unique<pros::Task>(controller_status_task, "Controller Status");
}
