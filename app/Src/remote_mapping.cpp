#include "remote_mapping.hpp"
#include "bmi088.hpp"
#include "attitude.hpp"

namespace remote_mapping
{
constexpr float max_linear_speed_x = 0.5f; // 最大平移速度，m/s
constexpr float max_linear_speed_y = 0.3f;
constexpr float max_yaw_rate = 1.6f; // 最大旋转角速度，rad/s

chassis::velocity target_speed(const remotes::ps2::sample& input)
{
    chassis::velocity target = {};
    if (input.buttons.cross)
    {
        target = {0.0f, 0.0f, 0.0f};
    }
    else if (input.buttons.left)
    {
        target = {0.0f, 0.3f, 0.0f};
    }
    else if (input.buttons.right)
    {
        target = {0.0f, -0.3f, 0.0f};
    }
    else
    {
        target.vx = input.ly * max_linear_speed_x;
        target.vy = -input.lx * max_linear_speed_y; // lx 右 1 lx 左 -1
        target.vw = -input.rx * max_yaw_rate;
    }
    return target;
}
} // namespace remote_mapping
