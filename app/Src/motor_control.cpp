#include "motor_control.hpp"
#include "dji_motor.hpp"
#include "m2006.hpp"
#include "bsp_can.hpp"
#include "dji_manager.hpp"

namespace motor_control
{
volatile float front_left_ref_rad_s = 0.0f;
volatile float front_left_fdb_rad_s = 0.0f;
volatile float rear_left_ref_rad_s = 0.0f;
volatile float rear_left_fdb_rad_s = 0.0f;
volatile float rear_right_ref_rad_s = 0.0f;
volatile float rear_right_fdb_rad_s = 0.0f;
volatile float front_right_ref_rad_s = 0.0f;
volatile float front_right_fdb_rad_s = 0.0f;
motor::dji::m2006 wheel_front_left;
motor::dji::m2006 wheel_rear_left;
motor::dji::m2006 wheel_rear_right;  //-
motor::dji::m2006 wheel_front_right; //-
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
    wheel_front_left.speed_pid.max_iout = 1000.0f;
    wheel_front_left.speed_pid.tune(380.0f, 14.0f, 0.0f);
    wheel_rear_left.speed_pid.max_iout = 1000.0f;
    wheel_rear_left.speed_pid.tune(440.0f, 19.0f, 0.0f);
    wheel_rear_right.speed_pid.max_iout = 1000.0f;
    wheel_rear_right.speed_pid.tune(380.0f, 13.0f, 0.0f);
    wheel_front_right.speed_pid.max_iout = 1000.0f;
    wheel_front_right.speed_pid.tune(380.0f, 13.0f, 0.0f);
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

bool one_online(motor::dji::motor* motor)
{
    if (motor->motor_state == motor::state::offline)
    {
        return false;
    }
    return true;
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

void update_one(uint32_t now_us, bool type)
{
    // motor::dji::motor* motor = &wheel_front_left;
    // motor::dji::motor* motor = &wheel_front_right;
    // motor::dji::motor* motor = &wheel_rear_left;
    motor::dji::motor* motor = &wheel_rear_right;
    control.update_feedback(*motor);
    if (type)
    {
        set_target_speed(motor, 1.0f);
    }

    uint32_t elapsed_us = last_update_us == 0 ? 0 : now_us - last_update_us;
    last_update_us = now_us;
    float dt = elapsed_us / 1000000.0f;
    control.set_period(dt);
    control.update();

    if (!one_online(motor))
    {
        clear_all();
    }
    if (!type)
    {
        clear_all();
    }
    control.transmit(now_us);
}

void update_all(const chassis::velocity& target, uint32_t now_us)
{
    control.update_feedback(wheel_front_left);
    control.update_feedback(wheel_rear_left);
    control.update_feedback(wheel_rear_right);
    control.update_feedback(wheel_front_right);

    chassis::wheel_speeds result = chassis::inverse_kinematics(target);
    // chassis::wheel_speeds result = {1.0f, 1.0f, 0.0f, 0.0f};
    set_target_speed(&wheel_front_left, result.front_left);
    set_target_speed(&wheel_rear_left, result.rear_left);
    set_target_speed(&wheel_rear_right, result.rear_right);
    set_target_speed(&wheel_front_right, result.front_right);
    uint32_t elapsed_us = last_update_us == 0 ? 0 : now_us - last_update_us;
    last_update_us = now_us;
    float dt = elapsed_us / 1000000.0f;
    control.set_period(dt);
    control.update();

    if (target.vw == 0.0f && target.vx == 0.0f && target.vy == 0.0f)
    {
        clear_all();
    }
    if (!all_online())
    {
        clear_all();
    }
    /* if (!one_online(&wheel_front_left) || !one_online(&wheel_rear_left))
    {
        clear_all();
    } */
    // front_left_ioutput = wheel_front_left.speed_pid.i_out;
    front_left_ref_rad_s = wheel_front_left.speed_pid.ref;
    front_left_fdb_rad_s = wheel_front_left.fdb.velocity;
    rear_left_ref_rad_s = wheel_rear_left.speed_pid.ref;
    rear_left_fdb_rad_s = wheel_rear_left.fdb.velocity;
    rear_right_ref_rad_s = wheel_rear_right.speed_pid.ref;
    rear_right_fdb_rad_s = wheel_rear_right.fdb.velocity;
    front_right_ref_rad_s = wheel_front_right.speed_pid.ref;
    front_right_fdb_rad_s = wheel_front_right.fdb.velocity;
    control.transmit(now_us);
}

chassis::velocity get_velocity()
{
    chassis::wheel_speeds feedback = {wheel_front_left.fdb.velocity, wheel_rear_left.fdb.velocity,
        wheel_rear_right.fdb.velocity, wheel_front_right.fdb.velocity};
    return chassis::forward_kinematics(feedback);
}
}; // namespace motor_control