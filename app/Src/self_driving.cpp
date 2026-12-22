#include "self_driving.hpp"
#include "chassis.hpp"
#include "vision.hpp"
#include "pid.hpp"
#include "cmath"
#include "motor_control.hpp"

namespace self_driving
{
constexpr float desired_z_m = 0.180f;
constexpr float desired_x_m = 0.0f;
constexpr float desired_w_rad = 0.0f;
constexpr float kx = 0.5f, ky = 5.0f, kw = 1.0f, kff = 0.8f;
constexpr float max_outx = 0.3f, max_outy = 1.0f, max_outw = 0.5f;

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

chassis::velocity actual{};

chassis::velocity target_speed()
{
    chassis::velocity target = {};
    const auto data = vision::read_latest();
    const uint32_t age_ms = HAL_GetTick() - data.received_ms;
    if ((data.valid & 1) && age_ms <= 200 && std::isfinite(data.x) && std::isfinite(data.z) &&
        std::isfinite(data.ry) && std::isfinite(data.vx) && std::isfinite(data.vz))
    {
        update_pid(vx, data.z / 1000);
        update_pid(vy, data.x / 1000);
        update_pid(vw, data.ry);
        chassis::velocity result = motor_control::get_velocity();
        actual = result;
        result.vx += data.vz / 1000;
        result.vy -= data.vx / 1000;
        target = {-vx.result, math::limit_abs(kff * result.vy + vy.result, max_outy),
            vw.result}; // v框 = v车 + v相对
    }
    else
    {
        vx.reset_state(desired_z_m, desired_z_m);
        vy.reset_state(desired_x_m, desired_x_m);
        vw.reset_state(desired_w_rad, desired_w_rad);
    }
    output = target;
    return target;
}
}; // namespace self_driving