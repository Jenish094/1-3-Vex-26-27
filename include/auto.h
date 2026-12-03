#pragma once
#include "movetopoint.hpp"
#include "odom.hpp"

namespace auton {

void toggle_auton();
void toggle_noodom();

void twenty_point_left();
void twenty_point_right();
void twenty_point_left_noodom();
void twenty_point_right_noodom();

void thirty_point_left();
void thirty_point_right();

void forty_point_left();
void forty_point_right();

void loading_routine();

void turn_test();

void skills_routine();

void nodrive();

void recorded_routine();

}