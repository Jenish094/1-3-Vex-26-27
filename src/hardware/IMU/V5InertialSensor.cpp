#include "hardware/IMU/V5InertialSensor.hpp"

#include "hardware/util.hpp"
#include "pros/error.h"

#include <cerrno>
#include <cmath>

namespace lemlib {

V5InertialSensor::V5InertialSensor(SmartPort port, Number scalar)
    : IMU(scalar), m_imu(static_cast<uint8_t>(port)) {}

V5InertialSensor::V5InertialSensor(const V5InertialSensor& other)
    : IMU(other), m_offset(other.m_offset), m_imu(other.m_imu) {}

V5InertialSensor V5InertialSensor::from_pros_imu(pros::Imu imu, Number scalar) {
    return V5InertialSensor(SmartPort{imu.get_port(), runtime_check_port}, scalar);
}

int32_t V5InertialSensor::calibrate() {
    return convertStatus(m_imu.reset(false));
}

int32_t V5InertialSensor::isCalibrated() const {
    const pros::ImuStatus status = m_imu.get_status();
    if (status == pros::ImuStatus::error) {
        return INT_MAX;
    }
    return status == pros::ImuStatus::ready;
}

int32_t V5InertialSensor::isCalibrating() const {
    return m_imu.is_calibrating();
}

int32_t V5InertialSensor::isConnected() const {
    return m_imu.get_status() == pros::ImuStatus::error ? 0 : 1;
}

Angle V5InertialSensor::getRotation() const {
    const double rotation = m_imu.get_rotation();
    if (rotation == PROS_ERR_F) {
        return Angle(INFINITY);
    }

    m_mutex.take();
    const Angle adjusted = m_offset + from_cDeg(Number{rotation * m_gyroScalar.internal()});
    m_mutex.give();
    return adjusted;
}

int32_t V5InertialSensor::setRotation(Angle rotation) {
    const int32_t result = convertStatus(m_imu.set_rotation(to_cDeg(rotation)));
    if (result != 0) {
        return result;
    }

    m_mutex.take();
    m_offset = 0_stDeg;
    m_mutex.give();
    return 0;
}

} // namespace lemlib
