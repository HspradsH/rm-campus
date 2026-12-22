#pragma once
#include "dji_motor.hpp"
#include "chassis.hpp"

namespace motor_control
{
bool register_all();
void clear_all();
bool all_online();
bool one_online(motor::dji::motor* motor);
void update_all(const chassis::velocity& target, uint32_t now_us);
void update_one(uint32_t now_us, bool type);
void set_target_speed(motor::dji::motor* motor, float target);
chassis::velocity get_velocity();
}; // namespace motor_control