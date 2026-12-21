#include "auto_exchange.hpp"
#include "bsp_pwm.hpp"

namespace auto_exchange
{

constexpr uint32_t lift_up_duration_ms = 4000U;
constexpr uint32_t open_shovel_duration_ms = 2000U;
constexpr uint32_t close_shovel_duration_ms = 1000U;
constexpr uint32_t lift_down_duration_ms = 4000U;

constexpr uint32_t start_pos_left = 1285U;
constexpr uint32_t end_pos_left = 1885U;
constexpr uint32_t start_pos_right = 1610U;
constexpr uint32_t end_pos_right = 1010U;

constexpr uint32_t lift_displacement = end_pos_left - start_pos_left;
constexpr uint32_t low_pos_left = 1000U;
constexpr uint32_t low_pos_right = start_pos_right + start_pos_left - low_pos_left;
constexpr float min_dif = static_cast<float>(low_pos_left) - static_cast<float>(start_pos_left);
constexpr float max_dif = static_cast<float>(end_pos_left) - static_cast<float>(start_pos_left);
constexpr uint32_t speed_us_per_s = 100U;

constexpr uint32_t shovel_closed_pos_left = 2000U;
constexpr uint32_t shovel_open_pos_left = 1000U;
constexpr uint32_t shovel_closed_pos_right = 2000U;
constexpr uint32_t shovel_open_pos_right = 1000U;
constexpr float shovel_min_dif = 0.0f;
constexpr float shovel_max_dif =
    static_cast<float>(shovel_closed_pos_right) - static_cast<float>(shovel_open_pos_right);

// 1000 ~ 2000
// 我们约定左边的是 ch1，右边的是 ch2
bool init()
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;
    using pnxtypes::status;

    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, start_pos_left) != status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, start_pos_right) != status::ok)
    {
        return false;
    }
    if (bsp::pwm::set_pulse_width_us(timer, channel::ch3, shovel_closed_pos_left) != status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch4, shovel_closed_pos_right) != status::ok)
    {
        return false;
    }

    auto* htim = bsp::peripherals::tim_handle(timer.instance);
    if (HAL_TIM_GenerateEvent(htim, TIM_EVENTSOURCE_UPDATE) != HAL_OK)
    {
        return false;
    }

    if (bsp::pwm::start(bsp::pwm::handle::tim1, bsp::pwm::channel::ch1) != pnxtypes::status::ok ||
        bsp::pwm::start(bsp::pwm::handle::tim1, bsp::pwm::channel::ch2) != pnxtypes::status::ok ||
        bsp::pwm::start(bsp::pwm::handle::tim1, bsp::pwm::channel::ch3) != pnxtypes::status::ok ||
        bsp::pwm::start(bsp::pwm::handle::tim1, bsp::pwm::channel::ch4) != pnxtypes::status::ok)
    {
        return false;
    }
    return true;
}

void lift_and_release::start(uint32_t ms)
{
    if (busy())
    {
        return;
    }
    start_lift_up(ms);
}

bool lift_and_release::set_pos()
{
    const auto offset = static_cast<int32_t>(lift_cur_pos);
    uint32_t lft = static_cast<uint32_t>(static_cast<int32_t>(start_pos_left) + offset);
    uint32_t rht = static_cast<uint32_t>(static_cast<int32_t>(start_pos_right) - offset);
    if (lft < low_pos_left)
    {
        lft = low_pos_left;
    }
    if (lft > end_pos_left)
    {
        lft = end_pos_left;
    }
    if (rht > low_pos_right)
    {
        rht = low_pos_right;
    }
    if (rht < end_pos_right)
    {
        rht = end_pos_right;
    }
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;
    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, lft) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, rht) != pnxtypes::status::ok)
    {

        stage_ = stage::fault;
        return false;
    }

    const auto shovel_offset = static_cast<int32_t>(shovel_cur_pos);
    lft = static_cast<uint32_t>(static_cast<int32_t>(shovel_closed_pos_left) - shovel_offset);
    rht = static_cast<uint32_t>(static_cast<int32_t>(shovel_closed_pos_right) - shovel_offset);
    if (lft > shovel_closed_pos_left)
    {
        lft = shovel_closed_pos_left;
    }
    if (lft < shovel_open_pos_left)
    {
        lft = shovel_open_pos_left;
    }
    if (rht > shovel_closed_pos_right)
    {
        rht = shovel_closed_pos_right;
    }
    if (rht < shovel_open_pos_right)
    {
        rht = shovel_open_pos_right;
    }
    if (bsp::pwm::set_pulse_width_us(timer, channel::ch3, lft) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch4, rht) != pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return false;
    }
    return true;
}

void lift_and_release::update(uint32_t ms, lift_motion motion, shovel_motion status)
{
    uint32_t dt_ms = ms - lst_upd_ms;
    lst_upd_ms = ms;
    if (failed())
    {
        return;
    }
    if (stage_ == stage::idle)
    {
        if (motion != lift_motion::hold)
        {
            float step_us = speed_us_per_s * dt_ms / 1000.0f;
            motion == lift_motion::up ? lift_cur_pos += step_us : lift_cur_pos -= step_us;
            if (lift_cur_pos < min_dif)
            {
                lift_cur_pos = min_dif;
            }
            if (lift_cur_pos > max_dif)
            {
                lift_cur_pos = max_dif;
            }
        }
        if (status != shovel_motion::hold)
        {
            float step_us = speed_us_per_s * dt_ms / 1000.0f;
            status == shovel_motion::open ? shovel_cur_pos += step_us : shovel_cur_pos -= step_us;
            if (shovel_cur_pos < shovel_min_dif)
            {
                shovel_cur_pos = shovel_min_dif;
            }
            if (shovel_cur_pos > shovel_max_dif)
            {
                shovel_cur_pos = shovel_max_dif;
            }
        }
        set_pos();
        return;
    }
    if (stage_ == stage::lift_up)
    {
        if (ms - stage_start_ms >= lift_up_duration_ms)
        {
            start_open_shovel(ms);
        }
        else
        {
            lift_up(ms);
        }
    }
    else if (stage_ == stage::open_shovel)
    {
        if (ms - stage_start_ms >= open_shovel_duration_ms)
        {
            start_close_shovel(ms);
        }
    }
    else if (stage_ == stage::close_shovel)
    {
        if (ms - stage_start_ms >= close_shovel_duration_ms)
        {

            start_lift_down(ms);
        }
    }
    else if (stage_ == stage::lift_down)
    {
        if (ms - stage_start_ms >= lift_down_duration_ms)
        {
            end_lift();
        }
        else
        {
            lift_down(ms);
        }
    }
}

void lift_and_release::end_lift()
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;
    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, start_pos_left) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, start_pos_right) != pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }
    stage_ = stage::idle;
    stage_start_ms = 0;
}

void lift_and_release::lift_up(uint32_t ms) // 1000 ~ 2000 2000 ms
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;
    uint32_t d = lift_displacement * (ms - stage_start_ms) / lift_up_duration_ms;
    uint32_t pulse_left = start_pos_left + d, pulse_right = start_pos_right - d;
    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, pulse_left) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, pulse_right) != pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }
}

void lift_and_release::lift_down(uint32_t ms)
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;
    uint32_t d = lift_displacement * (ms - stage_start_ms) / lift_down_duration_ms;
    uint32_t pulse_left = end_pos_left - d, pulse_right = end_pos_right + d;
    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, pulse_left) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, pulse_right) != pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }
}

void lift_and_release::start_lift_up(uint32_t ms) // 1000 ~ 2000
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;
    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, start_pos_left) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, start_pos_right) != pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }

    stage_ = stage::lift_up;
    stage_start_ms = ms;
    lift_cur_pos = 0.0f;
}

void lift_and_release::start_lift_down(uint32_t ms)
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;

    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, end_pos_left) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, end_pos_right) != pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }

    stage_ = stage::lift_down;
    stage_start_ms = ms;
}

void lift_and_release::start_open_shovel(uint32_t ms)
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;

    if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, end_pos_left) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch2, end_pos_right) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch3, shovel_open_pos_left) !=
            pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch4, shovel_open_pos_right) !=
            pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }

    stage_ = stage::open_shovel;
    stage_start_ms = ms;
}

void lift_and_release::start_close_shovel(uint32_t ms)
{
    const auto& timer = bsp::peripherals::tim1;
    using bsp::pwm::channel;

    if (bsp::pwm::set_pulse_width_us(timer, channel::ch3, shovel_closed_pos_left) !=
            pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch4, shovel_closed_pos_right) !=
            pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }

    stage_ = stage::close_shovel;
    stage_start_ms = ms;
    shovel_cur_pos = 0.0f;
}

} // namespace auto_exchange
