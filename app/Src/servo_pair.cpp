#include "servo_pair.hpp"
#include <cmath>

namespace servo
{
pair::pair(const config& cfg)
    : cfg_(cfg), cur_pos_(cfg.initial), target_pos_(cfg.initial)
{
}

bool pair::init()
{
    stage_ = stage::idle;
    has_timestamp_ = false;
    target_pos_ = cfg_.initial;
    return set_pos(cfg_.initial);
}

bool pair::set_pos(position pos)
{
    const auto write = [](bsp::pwm::channel channel, float pulse)
    {
        const auto us = static_cast<uint32_t>(std::round(pulse));
        return bsp::pwm::set_pulse_width_us(bsp::peripherals::tim1, channel, us)
               == pnxtypes::status::ok;
    };
    if (!write(cfg_.left_channel, pos.left) || !write(cfg_.right_channel, pos.right))
    {
        stage_ = stage::fault;
        return false;
    }
    cur_pos_ = pos;
    return true;
}

void pair::update(uint32_t ms, motion cmd)
{
    const uint32_t elapsed = has_timestamp_ ? ms - last_update_ms_ : 0U;
    last_update_ms_ = ms;
    has_timestamp_ = true;
    if (failed())
    {
        return;
    }
    if (cmd == motion::cancel)
    {
        target_pos_ = cur_pos_;
        stage_ = stage::idle;
        return;
    }

    if (!busy())
    {
        if (cmd == motion::hold)
        {
            return;
        }
        if (cmd == motion::start_tunnel)
        {
            target_pos_ = cfg_.tunnel;
            stage_ = stage::moving;
        }
        else if (cmd == motion::start_up || cmd == motion::start_down)
        {
            target_pos_ = cmd == motion::start_up ? cfg_.auto_max : cfg_.auto_min;
            stage_ = stage::moving;
        }
        else
        {
            target_pos_ = cmd == motion::up ? cfg_.manual_max : cfg_.manual_min;
        }
    }

    // 以较长的剩余行程计算本次进度，两路按同一比例靠近目标。
    const float speed = busy() ? cfg_.auto_speed : cfg_.manual_speed;
    const float step = speed * elapsed / 1000.0f;
    const float left = target_pos_.left - cur_pos_.left;
    const float right = target_pos_.right - cur_pos_.right;
    const float remaining = std::fmax(std::fabs(left), std::fabs(right));
    position next = target_pos_;
    if (remaining > step)
    {
        const float fraction = step / remaining;
        next = {cur_pos_.left + left * fraction, cur_pos_.right + right * fraction};
    }
    if ((next.left != cur_pos_.left || next.right != cur_pos_.right) && !set_pos(next))
    {
        return;
    }
    if (cur_pos_.left == target_pos_.left && cur_pos_.right == target_pos_.right)
    {
        stage_ = stage::idle;
    }
}
} // namespace servo
