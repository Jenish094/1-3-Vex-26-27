#include "hardware/Encoder/V5RotationSensor.hpp"

#include "hardware/util.hpp"
#include "pros/error.h"

#include <cerrno>
#include <cmath>
#include <cstdlib>

namespace lemlib {

V5RotationSensor::V5RotationSensor(ReversibleSmartPort port)
    : m_reversed(port.is_reversed()),
      m_port(std::abs(static_cast<int>(static_cast<int8_t>(port)))) {}

V5RotationSensor::V5RotationSensor(const V5RotationSensor& other)
    : m_offset(other.m_offset),
      m_reversed(other.m_reversed),
      m_port(other.m_port) {}

V5RotationSensor V5RotationSensor::from_pros_rot(pros::Rotation encoder) {
    const int port = static_cast<int>(encoder.get_port());
    return V5RotationSensor(ReversibleSmartPort{port, runtime_check_port});
}

int32_t V5RotationSensor::isConnected() const {
    pros::Rotation rotation(
        static_cast<int8_t>(m_reversed ? -m_port : m_port));
    return rotation.is_installed() ? 1 : 0;
}

Angle V5RotationSensor::getAngle() const {
    const pros::Rotation rotation(
        static_cast<int8_t>(m_reversed ? -m_port : m_port));
    const int32_t position = rotation.get_position();
    if (position == PROS_ERR) {
        return Angle(INFINITY);
    }

    m_mutex.take();
    const Angle angle = from_stDeg(Number{position / 100.0}) + m_offset;
    m_mutex.give();
    return angle;
}

int32_t V5RotationSensor::setAngle(Angle angle) {
    const pros::Rotation rotation(
        static_cast<int8_t>(m_reversed ? -m_port : m_port));
    const int32_t position = rotation.get_position();
    if (position == PROS_ERR) {
        return INT_MAX;
    }

    m_mutex.take();
    m_offset = angle - from_stDeg(Number{position / 100.0});
    m_mutex.give();
    return 0;
}

int32_t V5RotationSensor::isReversed() const {
    return m_reversed;
}

int32_t V5RotationSensor::setReversed(bool reversed) {
    const pros::Rotation rotation(static_cast<int8_t>(m_port));
    const int32_t result = convertStatus(rotation.set_reversed(reversed));
    if (result != 0) {
        return result;
    }

    m_mutex.take();
    m_reversed = reversed;
    m_mutex.give();
    return 0;
}

} // namespace lemlib
