#pragma once
#include "api.h"
#include "robot_hardware.hpp"

void controlsInit();
bool controlsUpdate();
void runDriverControls();
void startMotorTemperatureMonitor();
