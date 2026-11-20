#pragma once
#include "dji_motor.hpp"
#include "chassis.hpp"

namespace motor_control
{
bool register_all();
void clear_all();
bool all_online();
void update_all(const chassis::velocity& target, uint32_t now_us);
void set_target_speed(motor::dji::motor* motor, float target);
}; // namespace motor_control