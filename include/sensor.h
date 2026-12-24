#pragma once

#include "hardware/IMU/V5InertialSensor.hpp"
#include "hardware/Encoder/V5RotationSensor.hpp"

#include <memory>

extern std::unique_ptr<lemlib::V5InertialSensor> imu;
extern std::unique_ptr<lemlib::V5RotationSensor> left_encoder;
extern std::unique_ptr<lemlib::V5RotationSensor> right_encoder;
extern std::unique_ptr<lemlib::V5RotationSensor> back_encoder;

bool initializeLemLibSensors();
bool lemLibInit();
