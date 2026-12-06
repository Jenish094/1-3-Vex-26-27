#include "robot_hardware.hpp"
#include "main.h"
#include "movetopoint.hpp"
#include "odom.hpp"
#include "auto.h"
#include <cmath>
#include <cstdint>

namespace {

void driveForMilliseconds(int leftPower, int rightPower, std::uint32_t durationMs) {
        devices.Motors.MOTOR_L1.set(leftPower);
        devices.Motors.MOTOR_L2.set(leftPower);
        devices.Motors.MOTOR_R1.set(rightPower);
        devices.Motors.MOTOR_R2.set(rightPower);
        pros::delay(durationMs);
        devices.Motors.MOTOR_L1.set(0);
        devices.Motors.MOTOR_L2.set(0);
        devices.Motors.MOTOR_R1.set(0);
        devices.Motors.MOTOR_R2.set(0);
}

void driveStraightForMilliseconds(int power, std::uint32_t durationMs) {
        driveForMilliseconds(power, power, durationMs);
}

void turnForMilliseconds(int power, std::uint32_t durationMs) {
        driveForMilliseconds(-power, power, durationMs);
}

} // namespace

namespace auton {

void toggle_auton() {
        isAuton = true;

        devices.Motors.MOTOR_SCORE_ROLL.set(127);

        // Start the cascade, then immediately begin moving. Both commands run
        // concurrently because the motors remain powered while robot.move waits.
        devices.Motors.MOTOR_CASCADE_11WR.set(127);
        devices.Motors.MOTOR_CASCADE_11WL.set(127);
        const std::uint32_t cascadeStart = pros::millis();
        robot.move(-4, 110, 1000);
        const std::uint32_t cascadeElapsed = pros::millis() - cascadeStart;
        if (cascadeElapsed < 1500) {
                pros::delay(1500 - cascadeElapsed);
        }
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_INTAKE_11W.set(127);
        pros::delay(500);
        devices.Motors.MOTOR_INTAKE_11W.set(0);
        robot.move(5, 110, 1000);
        robot.move(-4, 110, 1000);
        robot.move(5, 110, 1000);

        robot.move(-5, 127, 1000);


        isAuton = false;
}

void toggle_noodom() {
        isAuton = true;

        devices.Motors.MOTOR_SCORE_ROLL.set(127);
        devices.Motors.MOTOR_CASCADE_11WR.set(127);
        devices.Motors.MOTOR_CASCADE_11WL.set(127);
        const std::uint32_t cascadeStart = pros::millis();
        driveStraightForMilliseconds(-110, 450);
        const std::uint32_t cascadeElapsed = pros::millis() - cascadeStart;
        if (cascadeElapsed < 1500) {
                pros::delay(1500 - cascadeElapsed);
        }
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_INTAKE_11W.set(127);
        pros::delay(500);
        devices.Motors.MOTOR_INTAKE_11W.set(0);
        driveStraightForMilliseconds(110, 560);
        driveStraightForMilliseconds(-110, 450);
        driveStraightForMilliseconds(110, 560);

        isAuton = false;
}

void twenty_point_left() {
        isAuton = true;

        toggle_auton();

        robot.turn(-94, 127, 1000);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);
        
        robot.move(-9, 127, 2000);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(1500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(110);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(-100);
        pros::delay(500);

        robot.move(3, 127, 1000);

        devices.Motors.MOTOR_SCORE_ROLL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(20);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(100);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(-10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        isAuton = false;
}

void twenty_point_right() {
        isAuton = true;

        toggle_auton();

        robot.turn(90, 127, 1000);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);
        
        robot.move(-9, 127, 2000);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(1500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(110);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(-100);
        pros::delay(500);

        robot.move(7, 127, 1000);

        devices.Motors.MOTOR_SCORE_ROLL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(20);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(100);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(-10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        isAuton = false;
}

namespace {

void runTwentyPointNoOdom(int turnPower) {
        isAuton = true;
        toggle_noodom();
        isAuton = true;

        driveStraightForMilliseconds(-127, 560);
        turnForMilliseconds(turnPower, 500);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        driveStraightForMilliseconds(-127, 1000);

        devices.Motors.MOTOR_SCORE_OPEN.set(10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(1500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(-100);
        pros::delay(500);

        driveStraightForMilliseconds(127, 350);

        devices.Motors.MOTOR_SCORE_ROLL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(20);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(100);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_OPEN.set(-10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        isAuton = false;
}

} // namespace

void twenty_point_left_noodom() {
        runTwentyPointNoOdom(127);
}

void twenty_point_right_noodom() {
        runTwentyPointNoOdom(-127);
}

void thirty_point_left() {
        isAuton = true;

        twenty_point_left();

        robot.move(2, 127, 1000);

        robot.turn(45, 127, 1000);

        devices.Motors.MOTOR_SCORE_ROLL.set(127);

        devices.Motors.MOTOR_SCORE_OPEN.set(-10);
        pros::delay(200);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        robot.move(-13, 72, 1000);

        pros::delay(500);


        devices.Motors.MOTOR_SCORE_OPEN.set(30);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(127);
        devices.Motors.MOTOR_CASCADE_11WL.set(127);
        pros::delay(2500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        robot.turn(-105, 127, 1000);

        robot.move(-8, 127, 1000);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(800);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(-127);

        robot.move(2, 127, 1000);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(1500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);


        isAuton = false;
}

void thirty_point_right() {
        isAuton = true;

        twenty_point_right();

        robot.move(2, 127, 1000);

        robot.turn(-45, 127, 1000);

        devices.Motors.MOTOR_SCORE_ROLL.set(127);

        devices.Motors.MOTOR_SCORE_OPEN.set(-10);
        pros::delay(200);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        robot.move(-13, 72, 1000);

        pros::delay(500);

        

        devices.Motors.MOTOR_SCORE_OPEN.set(30);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(127);
        devices.Motors.MOTOR_CASCADE_11WL.set(127);
        pros::delay(2500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        robot.turn(105, 127, 1000);

        robot.move(-8, 127, 1000);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(800);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(-127);

        robot.move(2, 127, 1000);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(1500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);


        isAuton = false;
}

void forty_point_left() {
        isAuton = true;

        thirty_point_left();

       robot.move(3, 127, 2000);

        robot.turn(-60, 127, 1000);

        devices.Motors.MOTOR_SCORE_OPEN.set(-30);
        pros::delay(400);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(127);

        robot.move(-10, 127, 2000);

        devices.Motors.MOTOR_SCORE_OPEN.set(30);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(127);
        devices.Motors.MOTOR_CASCADE_11WL.set(127);
        pros::delay(3300);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        

        robot.turn(-145, 100, 1000);

        robot.move(-9, 100, 2000);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(900);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(-127);


        isAuton = false;
}

void forty_point_right() {
        isAuton = true;

        thirty_point_right();

        robot.move(3, 127, 2000);

        robot.turn(-60, 127, 1000);

        devices.Motors.MOTOR_SCORE_OPEN.set(-30);
        pros::delay(400);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(127);

        robot.move(-10, 127, 2000);

        devices.Motors.MOTOR_SCORE_OPEN.set(30);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        devices.Motors.MOTOR_CASCADE_11WR.set(127);
        devices.Motors.MOTOR_CASCADE_11WL.set(127);
        pros::delay(3300);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        

        robot.turn(145, 100, 1000);

        robot.move(-9, 100, 2000);

        devices.Motors.MOTOR_CASCADE_11WR.set(-127);
        devices.Motors.MOTOR_CASCADE_11WL.set(-127);
        pros::delay(900);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        devices.Motors.MOTOR_SCORE_ROLL.set(-127);


        isAuton = false;
}


void loading_routine(){
        isAuton = true;
        static int nextCascadeDurationMs = 1000;
        const int cascadeDurationMs = nextCascadeDurationMs;

        /// for loading

        devices.Motors.MOTOR_SCORE_ROLL.set(127);

        robot.move(-4, 100, 1000);

        pros::delay(500);

        //pin now in claw 

        robot.move(4, 100, 1000);

        robot.turn(90, 100, 1000); //check if right direction

        robot.move(4, 100, 1000);

        //drive intake into wall to align straight

        devices.Motors.MOTOR_CASCADE_11WR.set(127);
        devices.Motors.MOTOR_CASCADE_11WL.set(127);
        devices.Motors.MOTOR_SCORE_OPEN.set(30);
        
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        pros::delay(cascadeDurationMs - 500);
        devices.Motors.MOTOR_CASCADE_11WR.set(0);
        devices.Motors.MOTOR_CASCADE_11WL.set(0);

        robot.move(-10, 80, 3000);

        pros::delay(500);

        devices.Motors.MOTOR_SCORE_ROLL.set(0);

        pros::Task cascadeDownTask([cascadeDurationMs] {
                devices.Motors.MOTOR_CASCADE_11WR.set(-127);
                devices.Motors.MOTOR_CASCADE_11WL.set(-127);
                pros::delay(cascadeDurationMs);
                devices.Motors.MOTOR_CASCADE_11WR.set(0);
                devices.Motors.MOTOR_CASCADE_11WL.set(0);
        }, "Cascade down");

        robot.move(10, 80, 3000);
        cascadeDownTask.join();

        devices.Motors.MOTOR_SCORE_OPEN.set(-10);
        pros::delay(500);
        devices.Motors.MOTOR_SCORE_OPEN.set(0);

        robot.move(2, 127, 1000);

        robot.turn(-90, 100, 1000); //check if right direction (check abive with other turn value)

        nextCascadeDurationMs += 1000;
        isAuton = false;
}

void turn_test() {
        isAuton = true;

        robot.turn(90, 60, 3000);

        isAuton = false;
}

void skills_routine() {
        isAuton = true; //need to add park to skills and try for a 30 point run (2 line pins)

        // forty_point_right();

        // robot.move(12, 100, 3000);

        // robot.turn(-90, 100, 1000);

        // loading_routine();

        robot.move(-20, 127, 10000);
        
        


        isAuton = false;
}

void recorded_routine() {
    isAuton = true;
    
    isAuton = false;
}

void nodrive() {
        isAuton = true;

        isAuton = false;
}

} // namespace