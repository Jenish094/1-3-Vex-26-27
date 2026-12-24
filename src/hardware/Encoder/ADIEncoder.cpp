#include "hardware/Encoder/ADIEncoder.hpp"

#include <cerrno>
#include <climits>
#include <cmath>

namespace lemlib {

ADIEncoder::ADIEncoder(pros::adi::Encoder encoder) : m_encoder(encoder) {}

ADIEncoder::ADIEncoder(ADIPair ports, bool reversed)
    : m_encoder(static_cast<uint8_t>(ports.first()),
                static_cast<uint8_t>(ports.second()), reversed) {}

ADIEncoder::ADIEncoder(SmartPort expanderPort, ADIPair ports, bool reversed)
    : m_encoder({static_cast<uint8_t>(expanderPort),
                 static_cast<uint8_t>(ports.first()),
                 static_cast<uint8_t>(ports.second())},
                reversed) {}

ADIEncoder::ADIEncoder(const ADIEncoder& other)
    : m_encoder(other.m_encoder), m_offset(other.m_offset) {}

int32_t ADIEncoder::isConnected() const {
    return m_encoder.get_value() == PROS_ERR ? INT_MAX : 1;
}

Angle ADIEncoder::getAngle() const {
    const int32_t ticks = m_encoder.get_value();
    if (ticks == PROS_ERR) {
        return Angle(INFINITY);
    }

    m_mutex.take();
    const Angle angle = from_stRot(Number{ticks / 360.0}) + m_offset;
    m_mutex.give();
    return angle;
}

int32_t ADIEncoder::setAngle(Angle angle) {
    const int32_t ticks = m_encoder.get_value();
    if (ticks == PROS_ERR) {
        return INT_MAX;
    }

    m_mutex.take();
    m_offset = angle - from_stRot(Number{ticks / 360.0});
    m_mutex.give();
    return 0;
}

} // namespace lemlib
