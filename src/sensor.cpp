#include "sensor.h"
#include "robot_hardware.hpp"

std::unique_ptr<lemlib::V5InertialSensor> imu;
std::unique_ptr<lemlib::V5RotationSensor> left_encoder;
std::unique_ptr<lemlib::V5RotationSensor> right_encoder;
std::unique_ptr<lemlib::V5RotationSensor> back_encoder;

bool initializeLemLibSensors() {
    if (imu != nullptr) {
        return true;
    }
    if (!devices.Sensors.IMU || !devices.Sensors.LEFT_ODOM ||
        !devices.Sensors.RIGHT_ODOM || !devices.Sensors.BACK_ODOM) {
        return false;
    }

    imu = std::make_unique<lemlib::V5InertialSensor>(
        lemlib::V5InertialSensor::from_pros_imu(*devices.Sensors.IMU));
    left_encoder = std::make_unique<lemlib::V5RotationSensor>(
        lemlib::V5RotationSensor::from_pros_rot(*devices.Sensors.LEFT_ODOM));
    right_encoder = std::make_unique<lemlib::V5RotationSensor>(
        lemlib::V5RotationSensor::from_pros_rot(*devices.Sensors.RIGHT_ODOM));
    back_encoder = std::make_unique<lemlib::V5RotationSensor>(
        lemlib::V5RotationSensor::from_pros_rot(*devices.Sensors.BACK_ODOM));
    return true;
}

