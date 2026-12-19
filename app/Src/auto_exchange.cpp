#include "auto_exchange.hpp"
#include "bsp_pwm.hpp"

namespace auto_exchange
{

constexpr uint32_t lift_up_duration_ms = 4000U;
constexpr uint32_t open_shovel_duration_ms = 2000U;
constexpr uint32_t close_shovel_duration_ms = 1000U;
constexpr uint32_t lift_down_duration_ms = 4000U;
constexpr uint32_t start_pos_left = 1300U;
constexpr uint32_t end_pos_left = 1800U;
constexpr uint32_t start_pos_right = 1610U;
constexpr uint32_t end_pos_right = 1110U;
constexpr uint32_t lift_displacement = end_pos_left - start_pos_left;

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

void lift_and_release::update(uint32_t ms)
{
    if (stage_ == stage::idle || failed())
    {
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
        bsp::pwm::set_pulse_width_us(timer, channel::ch3, 1500U) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch4, 1500U) != pnxtypes::status::ok)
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

    if (bsp::pwm::set_pulse_width_us(timer, channel::ch3, 1500U) != pnxtypes::status::ok ||
        bsp::pwm::set_pulse_width_us(timer, channel::ch4, 1500U) != pnxtypes::status::ok)
    {
        stage_ = stage::fault;
        return;
    }

    stage_ = stage::close_shovel;
    stage_start_ms = ms;
}

} // namespace auto_exchange
