#include "lemlib/config.hpp"
#include "lemlib/tracking/TrackingWheelOdom.hpp"
#include "main.h"
#include "robot_hardware.hpp"
#include "sensor.h"

namespace {
constexpr Length tracking_wheel_diameter = 2_in;
// Temporary offsets adapted from the template; tune these to the measured wheel positions.
constexpr Length left_tracking_wheel_offset = -3.75_in;
constexpr Length right_tracking_wheel_offset = 3.75_in;
constexpr Length back_tracking_wheel_offset = -1.6_in;

lemlib::TrackingWheelOdometry* odometry = nullptr;
}

const lemlib::PID angular_pid(1.78, 0.0, 0.04);
const lemlib::PID lateral_pid(4.3, 0.0, 0.3);

const std::function<units::Pose()> pose_getter = []() {
    return odometry->getPose();
};

lemlib::MotorGroup left_motors(
    {LEFT_FRONT_PORT, LEFT_MIDDLE_PORT, LEFT_REAR_PORT}, 450_rpm);
lemlib::MotorGroup right_motors(
    {RIGHT_FRONT_PORT, RIGHT_MIDDLE_PORT, RIGHT_REAR_PORT}, 450_rpm);

const lemlib::ExitConditionGroup<AngleRange> angular_exit_conditions(
    std::vector{lemlib::ExitCondition<AngleRange>(0.5_stDeg, 100_msec)});
const lemlib::ExitConditionGroup<Length> lateral_exit_conditions(
    std::vector{lemlib::ExitCondition<Length>(5_in, 250_msec)});

const Length track_width = 14_in;
const Number drift_compensation = 0;
const Number angular_slew = 0;
const Number lateral_slew = 0;

bool lemLibInit() {
    if (odometry != nullptr) {
        return true;
    }

    if (!initializeLemLibSensors()) {
        return false;
    }

    int32_t calibrated = imu->isCalibrated();
    if (calibrated == INT32_MAX) {
        return false;
    }
    if (calibrated == 0) {
        if (imu->calibrate() == INT32_MAX) {
            return false;
        }

        int32_t calibrating = 0;
        do {
            calibrating = imu->isCalibrating();
            if (calibrating == INT32_MAX) {
                return false;
            }
            if (calibrating != 0) {
                pros::delay(10);
            }
        } while (calibrating != 0);

        calibrated = imu->isCalibrated();
        if (calibrated != 1) {
            return false;
        }
    }

    static lemlib::TrackingWheel left_wheel(
        left_encoder.get(), tracking_wheel_diameter, left_tracking_wheel_offset);
    static lemlib::TrackingWheel right_wheel(
        right_encoder.get(), tracking_wheel_diameter, right_tracking_wheel_offset);
    static lemlib::TrackingWheel back_wheel(
        back_encoder.get(), tracking_wheel_diameter, back_tracking_wheel_offset);
    static lemlib::TrackingWheelOdometry odometry_instance(
        {imu.get()}, {&left_wheel, &right_wheel}, {&back_wheel});

    odometry = &odometry_instance;
    odometry->setPose({0_in, 0_in, 0_stDeg});
    odometry->startTask(10_msec);
    return true;
}
