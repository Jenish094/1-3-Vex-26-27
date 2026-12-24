#include "hardware/Motor/Motor.hpp"

#include "hardware/util.hpp"
#include "pros/error.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <climits>

namespace lemlib {
namespace {

pros::Motor makeProsMotor(ReversibleSmartPort port) {
    return pros::Motor(static_cast<int8_t>(port));
}

pros::MotorBrake toProsBrakeMode(BrakeMode mode) {
    switch (mode) {
        case BrakeMode::COAST: return pros::MotorBrake::coast;
        case BrakeMode::BRAKE: return pros::MotorBrake::brake;
        case BrakeMode::HOLD: return pros::MotorBrake::hold;
        default: return pros::MotorBrake::coast;
    }
}

BrakeMode fromProsBrakeMode(pros::MotorBrake mode) {
    switch (mode) {
        case pros::MotorBrake::coast: return BrakeMode::COAST;
        case pros::MotorBrake::brake: return BrakeMode::BRAKE;
        case pros::MotorBrake::hold: return BrakeMode::HOLD;
        default: return BrakeMode::INVALID;
    }
}

} // namespace

Motor::Motor(ReversibleSmartPort port, AngularVelocity outputVelocity)
    : m_outputVelocity(outputVelocity), m_port(port) {}

Motor::Motor(const Motor& other)
    : m_outputVelocity(other.m_outputVelocity),
      m_offset(other.m_offset),
      m_port(other.m_port) {}

Motor Motor::from_pros_motor(const pros::Motor motor, AngularVelocity outputVelocity) {
    const int8_t port = static_cast<int8_t>(motor.get_port());
    const ReversibleSmartPort signedPort{
        motor.is_reversed() ? -port : port, runtime_check_port};
    return Motor(signedPort, outputVelocity);
}

int32_t Motor::move(Number percent) {
    const int32_t voltage = static_cast<int32_t>(
        std::clamp(percent.internal(), -1.0, 1.0) * 12000.0);
    return convertStatus(makeProsMotor(m_port).move_voltage(voltage));
}

int32_t Motor::moveVelocity(AngularVelocity velocity) {
    if (m_outputVelocity.internal() == 0.0) {
        errno = EINVAL;
        return INT_MAX;
    }
    return move(Number{velocity.internal() / m_outputVelocity.internal()});
}

int32_t Motor::brake() {
    return convertStatus(makeProsMotor(m_port).brake());
}

int32_t Motor::setBrakeMode(BrakeMode mode) {
    if (mode == BrakeMode::INVALID) {
        errno = EINVAL;
        return INT_MAX;
    }
    return convertStatus(makeProsMotor(m_port).set_brake_mode(toProsBrakeMode(mode)));
}

BrakeMode Motor::getBrakeMode() const {
    const pros::MotorBrake mode = makeProsMotor(m_port).get_brake_mode();
    if (mode == pros::MotorBrake::invalid) {
        return BrakeMode::INVALID;
    }
    return fromProsBrakeMode(mode);
}

int32_t Motor::isConnected() const {
    return makeProsMotor(m_port).is_installed();
}

Angle Motor::getAngle() const {
    const double position = makeProsMotor(m_port).get_position();
    if (position == PROS_ERR_F) {
        return Angle(INFINITY);
    }
    return from_stDeg(Number{position}) + m_offset;
}

int32_t Motor::setAngle(Angle angle) {
    const double position = makeProsMotor(m_port).get_position();
    if (position == PROS_ERR_F) {
        return INT_MAX;
    }
    m_offset = angle - from_stDeg(Number{position});
    return 0;
}

Angle Motor::getOffset() const {
    return m_offset;
}

int32_t Motor::setOffset(Angle offset) {
    m_offset = offset;
    return 0;
}

MotorType Motor::getType() const {
    return isConnected() == 1 ? MotorType::V5 : MotorType::INVALID;
}

int32_t Motor::isReversed() const {
    return makeProsMotor(m_port).is_reversed();
}

int32_t Motor::setReversed(bool reversed) {
    const int32_t result = convertStatus(makeProsMotor(m_port).set_reversed(reversed));
    if (result == 0) {
        m_port = m_port.set_reversed(reversed);
    }
    return result;
}

ReversibleSmartPort Motor::getPort() const {
    return m_port;
}

Current Motor::getCurrentLimit() const {
    const int32_t limit = makeProsMotor(m_port).get_current_limit();
    if (limit == PROS_ERR) {
        return Current(INFINITY);
    }
    return Current{limit / 1000.0};
}

int32_t Motor::setCurrentLimit(Current limit) {
    if (!std::isfinite(limit.internal()) || limit.internal() < 0.0) {
        errno = EINVAL;
        return INT_MAX;
    }
    return convertStatus(makeProsMotor(m_port).set_current_limit(
        static_cast<int32_t>(limit.internal() * 1000.0)));
}

Temperature Motor::getTemperature() const {
    const double temperature = makeProsMotor(m_port).get_temperature();
    if (temperature == PROS_ERR_F) {
        return Temperature(INFINITY);
    }
    return Temperature{temperature + 273.15};
}

int32_t Motor::setOutputVelocity(AngularVelocity outputVelocity) {
    if (!std::isfinite(outputVelocity.internal()) || outputVelocity.internal() <= 0.0) {
        errno = EINVAL;
        return INT_MAX;
    }
    m_outputVelocity = outputVelocity;
    return 0;
}

AngularVelocity Motor::getOutputVelocity() const {
    return m_outputVelocity;
}

} // namespace lemlib
