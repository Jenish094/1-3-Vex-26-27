#ifndef ROBOT_HARDWARE_HPP
#define ROBOT_HARDWARE_HPP

#include "api.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

using pros_adi_port = std::uint8_t;
using pros_standard_port = std::int8_t;

enum StandardPorts : pros_standard_port
{
        // Drivetrain
        LEFT_FRONT_PORT = 1,    // 11W
        LEFT_MIDDLE_PORT = 2,   // 5.5W
        LEFT_REAR_PORT = 3,     // 11W
        RIGHT_FRONT_PORT = 4,   // 11W
        RIGHT_MIDDLE_PORT = 5,  // 5.5W
        RIGHT_REAR_PORT = 6,    // 11W

        // Sensors
        IMU_PORT = 7,
        LEFT_ODOM_PORT = 8,     // 2in
        RIGHT_ODOM_PORT = 9,    // 2in
        BACK_ODOM_PORT = 10,    // 2in
        LIFT_ROTATION_PORT = 11,
        LEFT_DISTANCE_PORT = 12,
        RIGHT_DISTANCE_PORT = 13,
        OPTICAL_LEFT_PORT = 14,
        OPTICAL_RIGHT_PORT = 15,
        AI_VISION_PORT = 16,

        // Other Motors
        LIFT_LEFT_PORT = 17,    // 11W
        LIFT_RIGHT_PORT = 18,   // 11W
        TOGGLE_LEFT_PORT = 19,  // 5.5W
        TOGGLE_RIGHT_PORT = 20  // 5.5W
};

enum ThreeWire : pros_adi_port
{

        BRAKE_PORT = 'A',
        CLAW_PORT = 'B',
        LEFT_LIMIT_PORT = 'C',
        RIGHT_LIMIT_PORT = 'D'
};

struct MWrap
{
        std::unique_ptr<pros::Motor> motor;
        pros_standard_port port;
        std::optional<pros::motor_gearset_e_t> gearset;

        MWrap()
                : motor(nullptr),
                  port(0),
                  gearset(std::nullopt)
        {
        }

        explicit MWrap(pros_standard_port motorPort,
                       std::optional<pros::motor_gearset_e_t> motorGear = std::nullopt)
                : motor(nullptr),
                  port(motorPort),
                  gearset(motorGear)
        {
        }

        ~MWrap(void);

        void MWrap_Init()
        {
                if (motor) {
                        return;
                }

                motor = std::make_unique<pros::Motor>(port);
                motor->set_brake_mode(pros::MotorBrake::brake);
                if (gearset) {
                        motor->set_gearing(*gearset);
                }
        }

        double get_temperature() const
        {
                if (!motor) {
                        return 0.0;
                }
                double temp = motor->get_temperature();
                if (temp == PROS_ERR_F) {
                        return 0.0;
                }
                return temp;
        }

        void operator=(pros::Motor motorValue)
        {
                motor = std::make_unique<pros::Motor>(motorValue);
        }

        void set(int speed);
        void brake();
        void move_relative(double position, int velocity);
};

struct MGWrap
{
        std::vector<MWrap*> motors;
        float powerScale;

        MGWrap()
                : powerScale(1.0f)
        {
        }

        MGWrap(MWrap* first, MWrap* second, MWrap* third,
               float scale = 1.0f);

        void set(int speed)
        {
                const int output = static_cast<int>(speed * powerScale);
                for (MWrap* motor : motors) {
                        if (motor != nullptr) {
                                motor->set(output);
                        }
                }
        }
};

struct Hardware
{
        struct
        {
                MWrap LEFT_FRONT;
                MWrap LEFT_MIDDLE;
                MWrap LEFT_REAR;
                MWrap RIGHT_FRONT;
                MWrap RIGHT_MIDDLE;
                MWrap RIGHT_REAR;
                MWrap LIFT_LEFT;
                MWrap LIFT_RIGHT;
                MWrap TOGGLE_LEFT;
                MWrap TOGGLE_RIGHT;
        } Motors;

        struct
        {
                MGWrap DT_L;
                MGWrap DT_R;
        } MGroups;

        struct
        {
                std::unique_ptr<pros::adi::Pneumatics> BRAKE;
                std::unique_ptr<pros::adi::Pneumatics> CLAW;
        } Pneumatics;

        struct
        {
                std::unique_ptr<pros::Imu> IMU;
                std::unique_ptr<pros::Rotation> LEFT_ODOM;
                std::unique_ptr<pros::Rotation> RIGHT_ODOM;
                std::unique_ptr<pros::Rotation> BACK_ODOM;
                std::unique_ptr<pros::Rotation> LIFT_ROTATION;
                std::unique_ptr<pros::Distance> LEFT_DISTANCE;
                std::unique_ptr<pros::Distance> RIGHT_DISTANCE;
                std::unique_ptr<pros::Optical> OPTICAL_LEFT;
                std::unique_ptr<pros::Optical> OPTICAL_RIGHT;
                std::unique_ptr<pros::AIVision> AI_VISION;
                std::unique_ptr<pros::adi::DigitalIn> LEFT_LIMIT;
                std::unique_ptr<pros::adi::DigitalIn> RIGHT_LIMIT;
        } Sensors;

        std::unique_ptr<pros::Controller> PRIMARY_CONTROLLER;
        std::unique_ptr<pros::Controller> SECONDARY_CONTROLLER;

        Hardware(void);
        ~Hardware(void);

        void LoadPeripherals(void);
        void init(void);

        Hardware(const Hardware&) = delete;
        Hardware& operator=(const Hardware&) = delete;
};

extern Hardware devices;

#endif
