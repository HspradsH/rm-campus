#include "motor_control.hpp"
#include "dji_motor.hpp"
#include "m2006.hpp"
#include "bsp_can.hpp"
#include "dji_manager.hpp"

namespace motor_control
{
motor::dji::m2006 wheel_front_left;
motor::dji::m2006 wheel_rear_left;
motor::dji::m2006 wheel_rear_right;
motor::dji::m2006 wheel_front_right;
motor::dji::manager control;

bool register_all()
{
    // using namespace motor::dji;
    if (!control.register_motor(wheel_front_left, bsp::can::handle::can1, 0x201))
    {
        return false;
    }
    if (!control.register_motor(wheel_rear_left, bsp::can::handle::can1, 0x202))
    {
        return false;
    }
    if (!control.register_motor(wheel_rear_right, bsp::can::handle::can1, 0x203))
    {
        return false;
    }
    if (!control.register_motor(wheel_front_right, bsp::can::handle::can1, 0x204))
    {
        return false;
    }
    return true;
}

void set_target_speed(motor::dji::motor* motor, float target)
{
    motor->motor_mode = motor::mode::vel;
    motor->cmd.velocity = target;
}

void clear_all()
{
    wheel_front_left.motor_mode = motor::mode::relax;
    wheel_rear_left.motor_mode = motor::mode::relax;
    wheel_rear_right.motor_mode = motor::mode::relax;
    wheel_front_right.motor_mode = motor::mode::relax;
    wheel_front_left.speed_pid.clear();
    wheel_rear_left.speed_pid.clear();
    wheel_rear_right.speed_pid.clear();
    wheel_front_right.speed_pid.clear();
    wheel_front_left.update();
    wheel_rear_left.update();
    wheel_rear_right.update();
    wheel_front_right.update();
}

bool all_online()
{
    if (wheel_front_left.motor_state == motor::state::offline ||
        wheel_front_right.motor_state == motor::state::offline ||
        wheel_rear_left.motor_state == motor::state::offline ||
        wheel_rear_right.motor_state == motor::state::offline)
    {
        return false;
    }
    return true;
}

uint32_t last_update_us = 0;

void update_all(const chassis::velocity& target, uint32_t now_us)
{
    control.update_feedback(wheel_front_left);
    control.update_feedback(wheel_rear_left);
    control.update_feedback(wheel_rear_right);
    control.update_feedback(wheel_front_right);

    chassis::wheel_speeds result = chassis::inverse_kinematics(target);
    set_target_speed(&wheel_front_left, result.front_left);
    set_target_speed(&wheel_rear_left, result.rear_left);
    set_target_speed(&wheel_rear_right, result.rear_right);
    set_target_speed(&wheel_front_right, result.front_right);

    uint32_t elapsed_us = last_update_us == 0 ? 0 : now_us - last_update_us;
    last_update_us = now_us;
    float dt = elapsed_us / 1000000.0f;
    control.set_period(dt);
    control.update();

    if (!all_online())
    {
        clear_all();
    }
    control.transmit(now_us);
}
}; // namespace motor_control