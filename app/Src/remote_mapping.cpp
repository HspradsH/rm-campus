#include "remote_mapping.hpp"

namespace remote_mapping
{
constexpr float max_linear_speed = 0.3f; // 最大平移速度，m/s
constexpr float max_yaw_rate = 0.5f;     // 最大旋转角速度，rad/s

chassis::velocity target_speed(const remotes::ps2::sample& input)
{
    chassis::velocity target;
    target.vx = input.ly * max_linear_speed;
    target.vy = -input.lx * max_linear_speed;
    target.vw = -input.rx * max_yaw_rate;
    return target;
}
} // namespace remote_mapping