#include "self_driving.hpp"
#include "chassis.hpp"
#include "vision.hpp"
#include "pid.hpp"
#include "cmath"
#include "motor_control.hpp"

namespace self_driving
{
constexpr float desired_z_m = desired_z_mm / 1000.0f;
constexpr float desired_x_m = 0.0f;
constexpr float desired_w_rad = 0.0f;
constexpr float kx = 0.5f, ky = 3.0f, kw = 2.0f, kff = 0.8f;
constexpr float max_outx = 0.3f, max_outy = 1.0f, max_outw = 1.0f;

control::pid make_pid(float kp, float ki, float kd, float ref, float max_out)
{
    control::pid pid{kp, ki, kd, max_out, 0.5f};
    pid.ref = ref;
    return pid;
}

control::pid vx = make_pid(kx, 0.0f, 0.0f, desired_z_m, max_outx);
control::pid vy = make_pid(ky, 0.0f, 0.0f, 0.0f, max_outy);
control::pid vw = make_pid(kw, 0.0f, 0.0f, 0.0f, max_outw);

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
    vw.reset_state(desired_w_rad, desired_w_rad);
}

chassis::velocity target_speed(const vision::sample& data)
{
    chassis::velocity target = {};
    update_pid(vx, data.z / 1000);
    update_pid(vy, data.x / 1000);
    update_pid(vw, data.ry);
    SPEED = data.vx / 1000;
    chassis::velocity result = motor_control::get_velocity();
    actual = result;
    result.vx += data.vz / 1000;
    result.vy -= data.vx / 1000;
    bracket = result;
    target = {-vx.result, math::limit_abs(kff * result.vy + vy.result, max_outy),
        vw.result}; // v框 = v车 + v相对
    output = target;
    return target;
}

chassis::velocity exit_speed(const vision::sample& data)
{
    // 退出标签固定，只修正横向偏差和朝向。
    update_pid(vy, data.x / 1000);
    update_pid(vw, data.ry);
    return {0.0f, math::limit_abs(vy.result, 0.15f), vw.result};
}
}; // namespace self_driving
