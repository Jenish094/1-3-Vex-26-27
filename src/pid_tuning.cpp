#include "pid_tuning.hpp"

#include "lemlib/MotionHandler.hpp"
#include "lemlib/motions/moveToPoint.hpp"
#include "lemlib/motions/turnTo.hpp"
#include "pros/llemu.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "robot_hardware.hpp"
#include "sensor.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <optional>
#include <vector>

namespace {

constexpr double CASCADE_KP = 0.0;
constexpr double CASCADE_KI = 0.0;
constexpr double CASCADE_KD = 0.0;
constexpr double CASCADE_KG = 0.0;
constexpr double CHAINBAR_KP = 0.0;
constexpr double CHAINBAR_KI = 0.0;
constexpr double CHAINBAR_KD = 0.0;

constexpr double CASCADE_BASE_TARGET_DEG = 0.0;
constexpr double CASCADE_MID_HIGH_TARGET_DEG = 90.0;
constexpr double CHAINBAR_STOWED_TARGET_DEG = 0.0;
constexpr double CHAINBAR_EXTENDED_TARGET_DEG = 90.0;

constexpr double MAX_INTEGRAL_DEG_SECONDS = 100.0;
constexpr int PID_PERIOD_MS = 10;
constexpr int MECHANISM_HOLD_MS = 1500;
constexpr int DT_PAUSE_MS = 1000;
constexpr double MAX_VOLTAGE_MV = 12000.0;

enum class TuneRequest : int {
    None = 0,
    Cascade = 1,
    Chainbar = 2,
    Drivetrain = 3
};

std::atomic<int> pendingRequest{static_cast<int>(TuneRequest::None)};
std::optional<pros::Task> selectorTask;
bool drivetrainReady = false;

class CsvLogger {
public:
    bool open(const char* path) {
        file_ = std::fopen(path, "w");
        return file_ != nullptr;
    }

    bool writeHeader() {
        return file_ != nullptr &&
               std::fprintf(file_, "time_ms,subsystem,target,actual,error,voltage_mv\n") >= 0;
    }

    bool write(std::uint32_t timeMs, const char* subsystem, double target,
               double actual, double error, double voltageMv) {
        if (file_ == nullptr ||
            std::fprintf(file_, "%u,%s,%.4f,%.4f,%.4f,%.0f\n",
                         static_cast<unsigned>(timeMs), subsystem, target, actual,
                         error, voltageMv) < 0) {
            return false;
        }
        return true;
    }

    bool close() {
        if (file_ == nullptr) {
            return true;
        }
        FILE* file = file_;
        file_ = nullptr;
        return std::fclose(file) == 0;
    }

    ~CsvLogger() {
        if (file_ != nullptr) {
            std::fclose(file_);
        }
    }

private:
    FILE* file_ = nullptr;
};

class PidController {
public:
    PidController(double kP, double kI, double kD, double integralLimit)
        : kP_(kP), kI_(kI), kD_(kD), integralLimit_(integralLimit) {}

    void reset() {
        integral_ = 0.0;
        previousError_ = 0.0;
        hasPreviousError_ = false;
    }

    double update(double error, double feedforwardMv) {
        constexpr double dtSeconds = PID_PERIOD_MS / 1000.0;
        const double candidateIntegral = std::clamp(
            integral_ + error * dtSeconds, -integralLimit_, integralLimit_);
        const double derivative = hasPreviousError_
                                      ? (error - previousError_) / dtSeconds
                                      : 0.0;
        const double unsaturated = kP_ * error + kI_ * candidateIntegral +
                                   kD_ * derivative + feedforwardMv;
        const double voltage = std::clamp(
            unsaturated, -MAX_VOLTAGE_MV, MAX_VOLTAGE_MV);

        if (voltage == unsaturated ||
            (unsaturated > MAX_VOLTAGE_MV && error < 0.0) ||
            (unsaturated < -MAX_VOLTAGE_MV && error > 0.0)) {
            integral_ = candidateIntegral;
        }

        previousError_ = error;
        hasPreviousError_ = true;
        return voltage;
    }

private:
    double kP_;
    double kI_;
    double kD_;
    double integralLimit_;
    double integral_ = 0.0;
    double previousError_ = 0.0;
    bool hasPreviousError_ = false;
};

void setStatus(const char* message) {
    pros::lcd::print(4, "Tune: %s", message);
}

void queueRequest(TuneRequest request) {
    int expected = static_cast<int>(TuneRequest::None);
    if (!pendingRequest.compare_exchange_strong(expected, static_cast<int>(request))) {
        setStatus("Another request is queued");
        return;
    }
    setStatus("Request queued");
}

void cascadeButtonCallback() {
    queueRequest(TuneRequest::Cascade);
}

void chainbarButtonCallback() {
    queueRequest(TuneRequest::Chainbar);
}

void drivetrainButtonCallback() {
    queueRequest(TuneRequest::Drivetrain);
}

bool runMechanismStep(CsvLogger& logger, const char* subsystem,
                      pros::Rotation& sensor, double target,
                      PidController& controller, double feedforwardMv,
                      std::uint32_t routineStart, int durationMs,
                      MWrap* firstMotor, MWrap* secondMotor = nullptr) {
    controller.reset();
    std::uint32_t nextTick = pros::millis();
    const int sampleCount = durationMs / PID_PERIOD_MS;

    for (int sample = 0; sample < sampleCount; ++sample) {
        const std::int32_t rawPosition = sensor.get_position();
        if (rawPosition == PROS_ERR) {
            return false;
        }

        const double actual = rawPosition / 100.0;
        const double error = target - actual;
        const double voltage = controller.update(error, feedforwardMv);
        const auto command = static_cast<std::int32_t>(std::lround(voltage));

        if (firstMotor == nullptr || !firstMotor->motor ||
            firstMotor->motor->move_voltage(command) == PROS_ERR ||
            (secondMotor != nullptr &&
             (!secondMotor->motor || secondMotor->motor->move_voltage(command) == PROS_ERR))) {
            return false;
        }

        if (!logger.write(pros::millis() - routineStart, subsystem, target,
                          actual, error, voltage)) {
            return false;
        }
        pros::Task::delay_until(&nextTick, PID_PERIOD_MS);
    }
    return true;
}

bool prepareLogger(CsvLogger& logger, const char* path) {
    if (pros::usd::is_installed() == 0) {
        setStatus("SD card not installed");
        return false;
    }
    if (!logger.open(path)) {
        setStatus("Could not open CSV");
        return false;
    }
    if (!logger.writeHeader()) {
        setStatus("Could not write CSV");
        logger.close();
        return false;
    }
    return true;
}

void runCascadeTune() {
    if (!devices.Sensors.LIFT_ROTATION || !devices.Motors.LIFT_LEFT.motor ||
        !devices.Motors.LIFT_RIGHT.motor) {
        setStatus("Cascade hardware unavailable");
        return;
    }

    CsvLogger logger;
    if (!prepareLogger(logger, "/usd/cascade.csv")) {
        return;
    }

    PidController controller(CASCADE_KP, CASCADE_KI, CASCADE_KD,
                             MAX_INTEGRAL_DEG_SECONDS);
    const std::uint32_t start = pros::millis();
    const bool success =
        runMechanismStep(logger, "cascade", *devices.Sensors.LIFT_ROTATION,
                         CASCADE_MID_HIGH_TARGET_DEG, controller, CASCADE_KG,
                         start, MECHANISM_HOLD_MS, &devices.Motors.LIFT_LEFT,
                         &devices.Motors.LIFT_RIGHT) &&
        runMechanismStep(logger, "cascade", *devices.Sensors.LIFT_ROTATION,
                         CASCADE_BASE_TARGET_DEG, controller, CASCADE_KG,
                         start, MECHANISM_HOLD_MS, &devices.Motors.LIFT_LEFT,
                         &devices.Motors.LIFT_RIGHT);

    devices.Motors.LIFT_LEFT.motor->brake();
    devices.Motors.LIFT_RIGHT.motor->brake();
    const bool closed = logger.close();
    setStatus(success && closed ? "Cascade tune complete" : "Cascade tune failed");
}

void runChainbarTune() {
    if (!devices.Sensors.CHAINBAR_ROTATION || !devices.Motors.CHAINBAR_FLIP.motor) {
        setStatus("Chainbar hardware unavailable");
        return;
    }

    CsvLogger logger;
    if (!prepareLogger(logger, "/usd/chainbar.csv")) {
        return;
    }

    PidController controller(CHAINBAR_KP, CHAINBAR_KI, CHAINBAR_KD,
                             MAX_INTEGRAL_DEG_SECONDS);
    const std::uint32_t start = pros::millis();
    const bool success =
        runMechanismStep(logger, "chainbar", *devices.Sensors.CHAINBAR_ROTATION,
                         CHAINBAR_EXTENDED_TARGET_DEG, controller, 0.0,
                         start, MECHANISM_HOLD_MS, &devices.Motors.CHAINBAR_FLIP) &&
        runMechanismStep(logger, "chainbar", *devices.Sensors.CHAINBAR_ROTATION,
                         CHAINBAR_STOWED_TARGET_DEG, controller, 0.0,
                         start, MECHANISM_HOLD_MS, &devices.Motors.CHAINBAR_FLIP);

    devices.Motors.CHAINBAR_FLIP.motor->brake();
    const bool closed = logger.close();
    setStatus(success && closed ? "Chainbar tune complete" : "Chainbar tune failed");
}

double driveProgressInches(const units::Pose& pose, const units::Pose& start,
                           const units::V2Position& direction) {
    const Length dx = pose.x - start.x;
    const Length dy = pose.y - start.y;
    return to_in(dx * direction.x.internal() + dy * direction.y.internal());
}

bool drivetrainVoltage(double& voltageMv) {
    const std::array<MWrap*, 6> motors{
        &devices.Motors.LEFT_FRONT, &devices.Motors.LEFT_MIDDLE, &devices.Motors.LEFT_REAR,
        &devices.Motors.RIGHT_FRONT, &devices.Motors.RIGHT_MIDDLE, &devices.Motors.RIGHT_REAR};
    double sum = 0.0;
    for (const MWrap* motor : motors) {
        if (!motor->motor) {
            return false;
        }
        const std::int32_t measuredVoltage = motor->motor->get_voltage();
        if (measuredVoltage == PROS_ERR) {
            return false;
        }
        sum += std::abs(measuredVoltage);
    }
    voltageMv = sum / motors.size();
    return true;
}

template <typename ActualGetter>
bool logMotion(CsvLogger& logger, const char* subsystem, double target,
               std::uint32_t routineStart, ActualGetter getActual) {
    std::uint32_t nextTick = pros::millis();
    bool firstSample = true;
    while (firstSample || lemlib::motion_handler::isMoving()) {
        firstSample = false;
        const double actual = getActual();
        double voltageMv = 0.0;
        if (!std::isfinite(actual) || !drivetrainVoltage(voltageMv) ||
            !logger.write(pros::millis() - routineStart, subsystem, target,
                          actual, target - actual, voltageMv)) {
            return false;
        }
        if (lemlib::motion_handler::isMoving()) {
            pros::Task::delay_until(&nextTick, PID_PERIOD_MS);
        }
    }
    return true;
}

template <typename ActualGetter>
bool logPause(CsvLogger& logger, const char* subsystem, double target,
              std::uint32_t routineStart, ActualGetter getActual) {
    std::uint32_t nextTick = pros::millis();
    const int sampleCount = DT_PAUSE_MS / PID_PERIOD_MS;
    for (int sample = 0; sample < sampleCount; ++sample) {
        const double actual = getActual();
        double voltageMv = 0.0;
        if (!std::isfinite(actual) || !drivetrainVoltage(voltageMv) ||
            !logger.write(pros::millis() - routineStart, subsystem, target,
                          actual, target - actual, voltageMv)) {
            return false;
        }
        pros::Task::delay_until(&nextTick, PID_PERIOD_MS);
    }
    return true;
}

void runDrivetrainTune() {
    if (!drivetrainReady || !pose_getter) {
        setStatus("LemLib drivetrain unavailable");
        return;
    }

    CsvLogger logger;
    if (!prepareLogger(logger, "/usd/dt.csv")) {
        return;
    }

    const units::Pose startPose = pose_getter();
    const units::V2Position direction = units::V2Position::unitVector(startPose.orientation);
    const units::V2Position driveTarget(
        startPose.x + direction.x.internal() * 24_in,
        startPose.y + direction.y.internal() * 24_in);
    const std::uint32_t start = pros::millis();

    lemlib::motion_handler::move([driveTarget]() {
        lemlib::MoveToPointSettings settings;
        settings.exitConditions = lemlib::ExitConditionGroup<Length>(
            std::vector{lemlib::ExitCondition<Length>(1_in, 100_msec)});
        lemlib::moveToPoint(driveTarget, 10_sec, {}, settings);
    });

    const auto getDriveProgress = [&]() {
        return driveProgressInches(pose_getter(), startPose, direction);
    };
    bool success = logMotion(logger, "drive", 24.0, start, getDriveProgress) &&
                   logPause(logger, "drive_pause", 24.0, start, getDriveProgress);

    if (success) {
        lemlib::motion_handler::move([]() {
            lemlib::turnTo(90_stDeg, 10_sec, {}, {});
        });
        const auto getHeading = []() {
            return to_stDeg(pose_getter().orientation);
        };
        success = logMotion(logger, "turn", 90.0, start, getHeading) &&
                  logPause(logger, "turn_pause", 90.0, start, getHeading);
    }

    if (lemlib::motion_handler::isMoving()) {
        lemlib::motion_handler::cancel();
    }
    const bool closed = logger.close();
    setStatus(success && closed ? "Drivetrain tune complete" : "Drivetrain tune failed");
}

void selectorWorker() {
    while (true) {
        const auto request = static_cast<TuneRequest>(pendingRequest.exchange(
            static_cast<int>(TuneRequest::None)));
        switch (request) {
            case TuneRequest::Cascade:
                runCascadeTune();
                break;
            case TuneRequest::Chainbar:
                runChainbarTune();
                break;
            case TuneRequest::Drivetrain:
                runDrivetrainTune();
                break;
            case TuneRequest::None:
                break;
        }
        pros::Task::delay(PID_PERIOD_MS);
    }
}

} // namespace

void initializePidTuningSelector(bool isDrivetrainReady) {
    drivetrainReady = isDrivetrainReady;

    pros::lcd::print(0, "Btn 0 Left: Cascade PID Tune");
    pros::lcd::print(1, "Btn 1 Center: Chainbar PID Tune");
    pros::lcd::print(2, "Btn 2 Right: DT PID Tune");
    pros::lcd::print(3, "Status: Ready");
    pros::lcd::register_btn0_cb(cascadeButtonCallback);
    pros::lcd::register_btn1_cb(chainbarButtonCallback);
    pros::lcd::register_btn2_cb(drivetrainButtonCallback);

    if (!selectorTask.has_value()) {
        selectorTask.emplace(selectorWorker, TASK_PRIORITY_DEFAULT,
                             TASK_STACK_DEPTH_DEFAULT, "PID Selector");
        if (selectorTask->get_state() == pros::E_TASK_STATE_INVALID) {
            setStatus("Could not start worker");
        }
    }
}
