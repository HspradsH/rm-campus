#include "self_driving.hpp"
#include "chassis.hpp"
#include "vision.hpp"
#include "pid.hpp"
#include "cmath"

namespace self_driving
{
constexpr float desired_z_m = 0.01f;
constexpr float desired_x_m = 0.0f;
constexpr float desired_w_rad = 0.0f;
constexpr float kz = 0.1f, kx = 0.1f, kw = 0.1f;

control::pid make_pid(float kp, float ki, float kd, float ref)
{
    control::pid pid{kp, ki, kd, 0.5f, 0.3f};
    pid.ref = ref;
    return pid;
}

control::pid vx = make_pid(0.5f, 0.0f, 0.0f, desired_z_m);
control::pid vy = make_pid(0.5f, 0.0f, 0.0f, 0.0f);
control::pid vw = make_pid(2.0f, 0.0f, 0.0f, 0.0f);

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
    if (data.valid && age_ms <= 200 && std::isfinite(data.x) && std::isfinite(data.z) &&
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