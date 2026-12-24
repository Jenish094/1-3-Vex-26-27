#include "main.h"
#include "lemlib/lemlib.hpp"
#include "pid_tuning.hpp"
#include "robot_hardware.hpp"
#include "sensor.h"

namespace {

bool setDrivetrainBrakeMode(pros::MotorBrake mode) {
	bool succeeded = true;
	for (MWrap* motor : {&devices.Motors.LEFT_FRONT,
						 &devices.Motors.LEFT_MIDDLE,
						 &devices.Motors.LEFT_REAR,
						 &devices.Motors.RIGHT_FRONT,
						 &devices.Motors.RIGHT_MIDDLE,
						 &devices.Motors.RIGHT_REAR}) {
		if (!motor->motor || motor->motor->set_brake_mode(mode) != PROS_SUCCESS) {
			succeeded = false;
		}
	}
	return succeeded;
}

void reportBrakeModeFailure() {
	pros::lcd::set_text(2, "Drivetrain brake mode failed");
}

} // namespace

void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "1/3");
	devices.init();
	const bool lemLibReady = lemLibInit();
	if (!lemLibReady) {
		pros::lcd::set_text(2, "LemLib initialization failed");
	}
	initializePidTuningSelector(lemLibReady);
}


void disabled() {
	if (!setDrivetrainBrakeMode(pros::MotorBrake::coast)) {
		reportBrakeModeFailure();
	}
}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {
	if (!setDrivetrainBrakeMode(pros::MotorBrake::brake)) {
		reportBrakeModeFailure();
	}
}