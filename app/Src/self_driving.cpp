#include "self_driving.hpp"
#include "chassis.hpp"
#include "vision.hpp"
#include "pid.hpp"
#include "cmath"

namespace self_driving
{
constexpr float desired_z_m = 0.200f;
constexpr float desired_x_m = 0.0f;
constexpr float desired_w_rad = 0.0f;
constexpr float kx = 15.0f, ky = 15.0f, kw = 15.0f;
constexpr float max_outx = 1.5f, max_outy = 2.3f, max_outw = 5.0f;

control::pid make_pid(float kp, float ki, float kd, float ref, float max_out)
{
    control::pid pid{kp, ki, kd, max_out, 0.5f};
    pid.ref = ref;
    return pid;
}

control::pid vx = make_pid(kx, 0.0f, 0.0f, desired_z_m, max_outx);
control::pid vy = make_pid(ky, 0.0f, 0.0f, 0.0f, max_outy);
control::pid vw = make_pid(kw, 0.0f, 0.0f, 0.0f, max_outw);

void update_pid(control::pid& p, float fdb)
{
    p.fdb = fdb;
    p.update();
}

chassis::velocity target_speed()
{
    chassis::velocity target = {};
    const auto data = vision::read_latest();
    const uint32_t age_ms = HAL_GetTick() - data.received_ms;
    if ((data.valid & 1) && age_ms <= 200 && std::isfinite(data.x) && std::isfinite(data.z) &&
        std::isfinite(data.ry))
    {
        update_pid(vx, data.z / 1000);
        update_pid(vy, data.x / 1000);
        update_pid(vw, data.ry);
        target = {-vx.result, vy.result, vw.result};
    }
    return target;
}
}; // namespace self_driving