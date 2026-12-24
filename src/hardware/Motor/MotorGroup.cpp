#include "hardware/Motor/MotorGroup.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cmath>
#include <limits>

namespace lemlib {
namespace {

class MutexGuard {
    public:
        explicit MutexGuard(pros::Mutex& mutex) : m_mutex(mutex) {
            m_mutex.take();
        }
        ~MutexGuard() {
            m_mutex.give();
        }
    private:
        pros::Mutex& m_mutex;
};

int32_t combineStatus(int32_t current, int32_t next) {
    if (next == 0) {
        return 0;
    }
    return current;
}

bool validVelocity(AngularVelocity velocity) {
    return std::isfinite(velocity.internal()) && velocity.internal() > 0.0;
}

} // namespace

MotorGroup::MotorGroup(AngularVelocity outputVelocity)
    : m_outputVelocity(outputVelocity) {}

MotorGroup::MotorGroup(
    const std::initializer_list<ReversibleSmartPort>& ports,
    AngularVelocity outputVelocity)
    : m_outputVelocity(outputVelocity) {
    for (ReversibleSmartPort port : ports) {
        m_motors.push_back({port, false, 0_stDeg});
    }
}

MotorGroup::MotorGroup(const MotorGroup& other)
    : m_brakeMode(other.m_brakeMode),
      m_outputVelocity(other.m_outputVelocity),
      m_motors(other.getMotorInfo()) {}

MotorGroup MotorGroup::from_pros_group(
    const pros::MotorGroup group, AngularVelocity outputVelocity) {
    MotorGroup result(outputVelocity);
    for (int8_t port : group.get_port_all()) {
        result.addMotor(ReversibleSmartPort{port, runtime_check_port});
    }
    return result;
}

int32_t MotorGroup::move(Number percent) {
    MutexGuard lock(m_mutex);
    int32_t result = INT_MAX;
    for (const MotorInfo& info : m_motors) {
        result = combineStatus(result, Motor(info.port, m_outputVelocity).move(percent));
    }
    if (result != 0 && m_motors.empty()) {
        errno = ENODEV;
    }
    return result;
}

int32_t MotorGroup::moveVelocity(AngularVelocity velocity) {
    MutexGuard lock(m_mutex);
    int32_t result = INT_MAX;
    for (const MotorInfo& info : m_motors) {
        result = combineStatus(
            result, Motor(info.port, m_outputVelocity).moveVelocity(velocity));
    }
    if (result != 0 && m_motors.empty()) {
        errno = ENODEV;
    }
    return result;
}

int32_t MotorGroup::brake() {
    MutexGuard lock(m_mutex);
    int32_t result = INT_MAX;
    for (const MotorInfo& info : m_motors) {
        result = combineStatus(result, Motor(info.port, m_outputVelocity).brake());
    }
    if (result != 0 && m_motors.empty()) {
        errno = ENODEV;
    }
    return result;
}

int32_t MotorGroup::setBrakeMode(BrakeMode mode) {
    if (mode == BrakeMode::INVALID) {
        errno = EINVAL;
        return INT_MAX;
    }

    MutexGuard lock(m_mutex);
    int32_t result = INT_MAX;
    for (const MotorInfo& info : m_motors) {
        result = combineStatus(
            result, Motor(info.port, m_outputVelocity).setBrakeMode(mode));
    }
    if (result != 0 && m_motors.empty()) {
        errno = ENODEV;
    }
    if (result == 0) {
        m_brakeMode = mode;
    }
    return result;
}

BrakeMode MotorGroup::getBrakeMode() const {
    MutexGuard lock(m_mutex);
    for (const MotorInfo& info : m_motors) {
        Motor motor(info.port, m_outputVelocity);
        if (motor.isConnected() == 1) {
            return motor.getBrakeMode();
        }
    }
    errno = ENODEV;
    return BrakeMode::INVALID;
}

int32_t MotorGroup::isConnected() const {
    MutexGuard lock(m_mutex);
    for (const MotorInfo& info : m_motors) {
        const int32_t connected = Motor(info.port, m_outputVelocity).isConnected();
        if (connected == 1) {
            return 1;
        }
    }
    return 0;
}

Angle MotorGroup::getAngle() const {
    MutexGuard lock(m_mutex);
    Angle total = 0_stDeg;
    int32_t connectedCount = 0;

    for (MotorInfo& info : m_motors) {
        Motor motor(info.port, m_outputVelocity);
        if (motor.isConnected() != 1) {
            info.connectedLastCycle = false;
            continue;
        }

        if (!info.connectedLastCycle) {
            info.offset = configureMotor(info.port);
            info.connectedLastCycle = true;
        }

        const Angle angle = motor.getAngle();
        if (!std::isfinite(angle.internal())) {
            info.connectedLastCycle = false;
            continue;
        }
        total += angle + info.offset;
        ++connectedCount;
    }

    if (connectedCount == 0) {
        errno = ENODEV;
        return Angle(INFINITY);
    }
    return total / connectedCount;
}

int32_t MotorGroup::setAngle(Angle angle) {
    MutexGuard lock(m_mutex);
    int32_t connectedCount = 0;
    for (MotorInfo& info : m_motors) {
        Motor motor(info.port, m_outputVelocity);
        if (motor.isConnected() != 1) {
            info.connectedLastCycle = false;
            continue;
        }

        const Angle rawAngle = motor.getAngle();
        if (!std::isfinite(rawAngle.internal())) {
            continue;
        }
        info.offset = angle - rawAngle;
        info.connectedLastCycle = true;
        ++connectedCount;
    }
    if (connectedCount == 0) {
        errno = ENODEV;
        return INT_MAX;
    }
    return 0;
}

Current MotorGroup::getCurrentLimit() const {
    MutexGuard lock(m_mutex);
    Current total{0.0};
    int32_t connectedCount = 0;
    for (const MotorInfo& info : m_motors) {
        Motor motor(info.port, m_outputVelocity);
        if (motor.isConnected() != 1) {
            continue;
        }
        const Current limit = motor.getCurrentLimit();
        if (!std::isfinite(limit.internal())) {
            continue;
        }
        total += limit;
        ++connectedCount;
    }
    if (connectedCount == 0) {
        errno = ENODEV;
        return Current(INFINITY);
    }
    return total;
}

int32_t MotorGroup::setCurrentLimit(Current limit) {
    if (!std::isfinite(limit.internal()) || limit.internal() < 0.0) {
        errno = EINVAL;
        return INT_MAX;
    }

    MutexGuard lock(m_mutex);
    if (m_motors.empty()) {
        errno = ENODEV;
        return INT_MAX;
    }

    const Current perMotor{limit.internal() / m_motors.size()};
    int32_t result = INT_MAX;
    for (const MotorInfo& info : m_motors) {
        result = combineStatus(
            result, Motor(info.port, m_outputVelocity).setCurrentLimit(perMotor));
    }
    return result;
}

std::vector<Temperature> MotorGroup::getTemperatures() const {
    MutexGuard lock(m_mutex);
    std::vector<Temperature> temperatures;
    temperatures.reserve(m_motors.size());
    for (const MotorInfo& info : m_motors) {
        temperatures.push_back(
            Motor(info.port, m_outputVelocity).getTemperature());
    }
    return temperatures;
}

int32_t MotorGroup::setOutputVelocity(AngularVelocity outputVelocity) {
    if (!validVelocity(outputVelocity)) {
        errno = EINVAL;
        return INT_MAX;
    }
    MutexGuard lock(m_mutex);
    m_outputVelocity = outputVelocity;
    return 0;
}

AngularVelocity MotorGroup::getOutputVelocity() const {
    MutexGuard lock(m_mutex);
    return m_outputVelocity;
}

int32_t MotorGroup::getSize() const {
    MutexGuard lock(m_mutex);
    int32_t size = 0;
    for (const MotorInfo& info : m_motors) {
        size += Motor(info.port, m_outputVelocity).isConnected() == 1;
    }
    return size;
}

int32_t MotorGroup::addMotor(ReversibleSmartPort port) {
    MutexGuard lock(m_mutex);
    const int8_t portNumber = static_cast<int8_t>(port);
    for (const MotorInfo& info : m_motors) {
        if (std::abs(static_cast<int>(static_cast<int8_t>(info.port))) ==
            std::abs(static_cast<int>(portNumber))) {
            errno = EEXIST;
            return INT_MAX;
        }
    }

    const Angle offset = configureMotor(port);
    const int32_t connected = Motor(port, m_outputVelocity).isConnected();
    m_motors.push_back({port, connected == 1, offset});

    if (m_brakeMode != BrakeMode::INVALID) {
        const int32_t brakeStatus =
            Motor(port, m_outputVelocity).setBrakeMode(m_brakeMode);
        if (brakeStatus != 0) {
            return INT_MAX;
        }
    }
    return std::isfinite(offset.internal()) ? 0 : INT_MAX;
}

int32_t MotorGroup::addMotor(Motor motor) {
    return addMotor(motor.getPort());
}

int32_t MotorGroup::addMotor(Motor motor, bool reversed) {
    return addMotor(motor.getPort().set_reversed(reversed));
}

void MotorGroup::removeMotor(ReversibleSmartPort port) {
    MutexGuard lock(m_mutex);
    const int target = std::abs(static_cast<int>(static_cast<int8_t>(port)));
    std::erase_if(m_motors, [target](const MotorInfo& info) {
        return std::abs(static_cast<int>(static_cast<int8_t>(info.port))) == target;
    });
}

void MotorGroup::removeMotor(Motor motor) {
    removeMotor(motor.getPort());
}

Angle MotorGroup::configureMotor(ReversibleSmartPort port) const {
    Angle total = 0_stDeg;
    int32_t count = 0;
    const int target = std::abs(static_cast<int>(static_cast<int8_t>(port)));

    for (const MotorInfo& info : m_motors) {
        if (std::abs(static_cast<int>(static_cast<int8_t>(info.port))) == target) {
            continue;
        }
        Motor motor(info.port, m_outputVelocity);
        if (motor.isConnected() != 1) {
            continue;
        }
        const Angle angle = motor.getAngle() + info.offset;
        if (!std::isfinite(angle.internal())) {
            continue;
        }
        total += angle;
        ++count;
    }

    if (count == 0) {
        return 0_stDeg;
    }

    const Angle average = total / count;
    const Angle rawAngle = Motor(port, m_outputVelocity).getAngle();
    return std::isfinite(rawAngle.internal()) ? average - rawAngle : 0_stDeg;
}

const std::vector<Motor> MotorGroup::getMotors() const {
    MutexGuard lock(m_mutex);
    std::vector<Motor> motors;
    motors.reserve(m_motors.size());
    for (const MotorInfo& info : m_motors) {
        Motor motor(info.port, m_outputVelocity);
        motor.setOffset(info.offset);
        motors.push_back(motor);
    }
    return motors;
}

const std::vector<MotorGroup::MotorInfo> MotorGroup::getMotorInfo() const {
    MutexGuard lock(m_mutex);
    return m_motors;
}

} // namespace lemlib
