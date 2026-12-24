#include "hardware/IMU/IMU.hpp"

#include <cmath>
#include <cerrno>
#include <climits>

namespace lemlib {

IMU::IMU(Number scalar) : m_gyroScalar(scalar) {}

IMU::IMU(const IMU& other) : m_gyroScalar(other.m_gyroScalar) {}

int32_t IMU::setGyroScalar(Number scalar) {
    if (!std::isfinite(scalar.internal())) {
        errno = EINVAL;
        return INT_MAX;
    }

    m_mutex.take();
    m_gyroScalar = scalar;
    m_mutex.give();
    return 0;
}

Number IMU::getGyroScalar() const {
    m_mutex.take();
    const Number scalar = m_gyroScalar;
    m_mutex.give();
    return scalar;
}

} // namespace lemlib
