#include "remote_mapping.hpp"
#include "constrains.hpp"

namespace remote_mapping
{
constexpr float max_linear_speed_x = 0.5f; // 最大平移速度，m/s
constexpr float max_linear_speed_y = 0.5f;
constexpr float max_yaw_rate = 1.4f; // 最大旋转角速度，rad/s
constexpr float max_slow_yaw_rate = 0.5f;
constexpr float button_speed = 0.1f;

static chassis::velocity target_speed(const remotes::ps2::sample& input)
{
    chassis::velocity target = {};
    if (input.buttons.up || input.buttons.down || input.buttons.left || input.buttons.right)
    {
        target.vx = (input.buttons.up - input.buttons.down) * button_speed;
        target.vy = (input.buttons.left - input.buttons.right) * button_speed;
        target.vw = 0.0f;
    }
    else
    {
        target.vx = input.ly * max_linear_speed_x;
        target.vy = -input.lx * max_linear_speed_y; // lx 右 1 lx 左 -1
        target.vw =
            math::limit_abs(-input.rx * max_yaw_rate + input.ry * max_slow_yaw_rate, max_yaw_rate);
    }
    return target;
}

// 每个肩键只在按下时决定是否组成组合键，直到松开才允许再次触发。
class shoulder_button
{
public:
    servo::motion read(bool pressed, bool square, bool blocked, servo::motion manual,
        servo::motion automatic)
    {
        if (!pressed)
        {
            held_ = false;
            consumed_ = false;
            return servo::motion::hold;
        }
        const bool rising = !held_;
        held_ = true;
        if (blocked)
        {
            consumed_ = true;
        }
        if (consumed_)
        {
            return servo::motion::hold;
        }
        if (square && rising)
        {
            consumed_ = true;
            return automatic;
        }
        return manual;
    }

private:
    bool held_ = false;
    bool consumed_ = false;
};

struct shoulder_pair
{
    shoulder_button up;
    shoulder_button down;

    servo::motion read(bool positive, bool negative, bool square, bool cancel)
    {
        using servo::motion;
        const bool blocked = cancel || (positive && negative);
        const auto first = up.read(positive, square, blocked, motion::up, motion::start_up);
        const auto second = down.read(negative, square, blocked, motion::down, motion::start_down);
        if (cancel)
        {
            return motion::cancel;
        }
        return positive ? first : second;
    }
};

command parse(const remotes::ps2::sample& input, bool exchange_active)
{
    static bool triangle_held = false;
    static bool select_held = false;
    static shoulder_pair lift;
    static shoulder_pair shovel;
    const auto& buttons = input.buttons;
    command result{};
    if (buttons.circle)
    {
        result.request = action::cancel;
    }
    else if (buttons.triangle && !triangle_held)
    {
        result.request = buttons.square ? action::toggle_exchange : action::toggle_follow;
    }
    triangle_held = buttons.triangle;
    result.stop_chassis = buttons.cross;
    result.target = target_speed(input);

    // 兑换期间按住的肩键，退出后必须松开再按。
    const bool blocked = exchange_active || result.request == action::toggle_exchange ||
                         result.request == action::cancel;
    result.servo_cmd.lift = lift.read(buttons.l1, buttons.l2, buttons.square, blocked);
    result.servo_cmd.shovel = shovel.read(buttons.r1, buttons.r2, buttons.square, blocked);
    if (buttons.select && !select_held && !blocked && !buttons.triangle &&
        !buttons.l1 && !buttons.l2 && !buttons.r1 && !buttons.r2)
    {
        result.servo_cmd = {servo::motion::start_tunnel, servo::motion::start_tunnel};
    }
    select_held = buttons.select;
    return result;
}
} // namespace remote_mapping
