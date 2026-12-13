#include "robot_hardware.hpp"

#include "pros/misc.h"
#include "pros/misc.hpp"

Hardware devices;

void MWrap::set(int speed)
{
        if (motor) {
                if (speed == 0) {
                        brake();
                } else {
                        motor->move(speed);
                }
        } else {
                MWrap_Init();
        }
}

void MWrap::brake()
{
        if (!motor) {
                MWrap_Init();
        }
        motor->brake();
}

void MWrap::move_relative(double position, int velocity)
{
        if (!motor) {
                MWrap_Init();
        }
        motor->move_relative(position, velocity);
}

MWrap::~MWrap(void) = default;

MGWrap::MGWrap(MWrap* first, MWrap* second, MWrap* third, float scale)
        : powerScale(scale)
{
        motors.reserve(3);
        motors.insert(motors.end(), {first, second, third});
}

void Hardware::LoadPeripherals(void)
{
        MGroups.DT_L = {&Motors.LEFT_FRONT, &Motors.LEFT_MIDDLE, &Motors.LEFT_REAR};
        MGroups.DT_R = {&Motors.RIGHT_FRONT, &Motors.RIGHT_MIDDLE, &Motors.RIGHT_REAR};

        Pneumatics.BRAKE = std::make_unique<pros::adi::Pneumatics>(BRAKE_PORT, false);
        Pneumatics.CLAW = std::make_unique<pros::adi::Pneumatics>(CLAW_PORT, false);
        PRIMARY_CONTROLLER = std::make_unique<pros::Controller>(
                pros::controller_id_e_t::E_CONTROLLER_MASTER);
        SECONDARY_CONTROLLER = std::make_unique<pros::Controller>(
                pros::controller_id_e_t::E_CONTROLLER_PARTNER);

        Sensors.IMU = std::make_unique<pros::Imu>(IMU_PORT);
        Sensors.LEFT_ODOM = std::make_unique<pros::Rotation>(LEFT_ODOM_PORT);
        Sensors.RIGHT_ODOM = std::make_unique<pros::Rotation>(RIGHT_ODOM_PORT);
        Sensors.BACK_ODOM = std::make_unique<pros::Rotation>(BACK_ODOM_PORT);
        Sensors.LIFT_ROTATION = std::make_unique<pros::Rotation>(LIFT_ROTATION_PORT);
        Sensors.LEFT_DISTANCE = std::make_unique<pros::Distance>(LEFT_DISTANCE_PORT);
        Sensors.RIGHT_DISTANCE = std::make_unique<pros::Distance>(RIGHT_DISTANCE_PORT);
        Sensors.OPTICAL_LEFT = std::make_unique<pros::Optical>(OPTICAL_LEFT_PORT);
        Sensors.OPTICAL_RIGHT = std::make_unique<pros::Optical>(OPTICAL_RIGHT_PORT);
        Sensors.AI_VISION = std::make_unique<pros::AIVision>(AI_VISION_PORT);
        Sensors.LEFT_LIMIT = std::make_unique<pros::adi::DigitalIn>(LEFT_LIMIT_PORT);
        Sensors.RIGHT_LIMIT = std::make_unique<pros::adi::DigitalIn>(RIGHT_LIMIT_PORT);
}

Hardware::Hardware(void)
        : Motors{
                  MWrap(LEFT_FRONT_PORT, pros::E_MOTOR_GEAR_BLUE),
                  MWrap(LEFT_MIDDLE_PORT, pros::E_MOTOR_GEAR_GREEN),  // 5.5W
                  MWrap(LEFT_REAR_PORT, pros::E_MOTOR_GEAR_BLUE),
                  MWrap(RIGHT_FRONT_PORT, pros::E_MOTOR_GEAR_BLUE),
                  MWrap(RIGHT_MIDDLE_PORT, pros::E_MOTOR_GEAR_GREEN), // 5.5W
                  MWrap(RIGHT_REAR_PORT, pros::E_MOTOR_GEAR_BLUE),
                  MWrap(LIFT_LEFT_PORT, pros::E_MOTOR_GEAR_GREEN), // 11W
                  MWrap(LIFT_RIGHT_PORT, pros::E_MOTOR_GEAR_GREEN), // 11W
                  MWrap(TOGGLE_LEFT_PORT, pros::E_MOTOR_GEAR_GREEN), // 5.5W
                  MWrap(TOGGLE_RIGHT_PORT, pros::E_MOTOR_GEAR_GREEN) // 5.5W
                }
{
}

void Hardware::init(void)
{
        LoadPeripherals();

        for (MWrap* motor : {&Motors.LEFT_FRONT, &Motors.LEFT_MIDDLE,
                             &Motors.LEFT_REAR, &Motors.RIGHT_FRONT,
                             &Motors.RIGHT_MIDDLE, &Motors.RIGHT_REAR,
                             &Motors.LIFT_LEFT, &Motors.LIFT_RIGHT,
                             &Motors.TOGGLE_LEFT, &Motors.TOGGLE_RIGHT}) {
                motor->MWrap_Init();
        }

        Sensors.LEFT_ODOM->reset_position();
        Sensors.RIGHT_ODOM->reset_position();
        Sensors.BACK_ODOM->reset_position();
        Sensors.LIFT_ROTATION->reset_position();
        Sensors.OPTICAL_LEFT->set_led_pwm(100);
        Sensors.OPTICAL_RIGHT->set_led_pwm(100);
        Sensors.IMU->reset(true);
}

Hardware::~Hardware(void) = default;
