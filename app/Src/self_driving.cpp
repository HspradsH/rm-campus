#include "self_driving.hpp"
#include "chassis.hpp"
#include "vision.hpp"
#include "pid.hpp"
#include "cmath"

namespace self_driving
{
constexpr float desired_z_m = desired_z_mm / 1000.0f;
constexpr float desired_x_m = 0.0f;
constexpr float x_desired_exit_m = x_desired_exit / 1000.0f;
constexpr float desired_w_rad = 0.0f;
constexpr float kx = 1.5f, ky = 8.0f, kw = 2.0f, kff = 0.0f;
constexpr float max_outx = 0.4f, max_outy = 1.0f, max_outw = 1.0f;
constexpr float ky_exit = 5.0f, max_outy_exit = 0.15f;

control::pid make_pid(float kp, float ki, float kd, float ref, float max_out)
{
    control::pid pid{kp, ki, kd, max_out, 0.5f};
    pid.ref = ref;
    return pid;
}

control::pid vx = make_pid(kx, 0.005f, 0.0f, desired_z_m, max_outx);
control::pid vy = make_pid(ky, 0.0f, 0.0f, desired_x_m, max_outy);
control::pid vy_exit = make_pid(ky_exit, 0.0f, 0.0f, x_desired_exit_m, max_outy_exit);
control::pid vw = make_pid(0.0f, 0.0f, 0.0f, 0.0f, max_outw);

chassis::velocity output{};

void update_pid(control::pid& p, float fdb)
{
    p.fdb = fdb;
    p.update();
}

volatile float SPEED;
chassis::velocity actual{}, bracket{};

void reset()
{
    vx.reset_state(desired_z_m, desired_z_m);
    vy.reset_state(desired_x_m, desired_x_m);
    vy_exit.reset_state(x_desired_exit_m, x_desired_exit_m);
    vw.reset_state(desired_w_rad, desired_w_rad);
}

chassis::velocity target_speed(const vision::sample& data)
{
    chassis::velocity target = {};
    update_pid(vx, data.z / 1000);
    update_pid(vy, data.x / 1000);
    update_pid(vw, data.ry);
    SPEED = data.vx / 1000;
    chassis::velocity result = actual;
    result.vx += data.vz / 1000;
    result.vy -= data.vx / 1000;
    bracket = result;
    target = {-vx.result, math::limit_abs(-0.45 + vy.result, max_outy),
        vw.result}; // v框 = v车 + v相对
    output = target;
    return target;
}

chassis::velocity exit_speed(const vision::sample& data)
{
    update_pid(vy_exit, data.x / 1000);
    update_pid(vw, data.ry);
    return {0.0f, vy_exit.result, vw.result};
}
}; // namespace self_driving
