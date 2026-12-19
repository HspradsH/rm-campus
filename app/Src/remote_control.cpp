#include "remote_control.hpp"
#include "ps2.hpp"
#include "user_config.hpp"
#include "main.h"
#include "led.hpp"
#include "motor_control.hpp"
#include "bsp_can.hpp"
#include "chassis.hpp"
#include "bsp_usart.hpp"
#include "vision.hpp"
#include "rfid_service.hpp"
#include "remote_mapping.hpp"
#include "bsp_pwm.hpp"
#include "auto_exchange.hpp"
#include "remoter.hpp"
#include "self_driving.hpp"

static TX_THREAD remote_thread;
alignas(8) static UCHAR remote_stack[2048];
static CHAR remote_name[] = "remote";
static constexpr ULONG remote_gap_ticks = 1;
static constexpr ULONG remote_period_ticks = 30;

static void remote_delay_gap()
{
    // 当前 1000 tick/s，保留实测有效的约 1 ms 间隔。
    tx_thread_sleep(remote_gap_ticks);
}

enum class mode
{
    control,
    self_moving
};

mode current_mode = mode::control;

auto_exchange::lift_and_release exchange;

// static remotes::ps2::button_state states;

static void handle_input_test(const remotes::ps2::sample& input)
{
    /* if (input.buttons.circle || input.buttons.square || input.buttons.triangle)
    {
        states = {};
        if (input.buttons.circle)
        {
            states.circle = 1;
        }
        if (input.buttons.square)
        {
            states.square = 1;
        }
        if (input.buttons.triangle)
        {
            states.triangle = 1;
        }
    }
    if (states.circle)
    {
        vision::send_mode(vision::mode::idle);
    }
    else if (states.square)
    {
        vision::send_mode(vision::mode::box_marker);
    }
    else if (states.triangle)
    {
        vision::send_mode(vision::mode::exit_marker);
    } */
    /* if (input.buttons.l1)
    {
        const auto& timer = bsp::peripherals::tim1;
        using bsp::pwm::channel;
        if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, 1500U) != pnxtypes::status::ok)
        {
            return;
        }
    }
    else if (input.buttons.l2)
    {
        const auto& timer = bsp::peripherals::tim1;
        using bsp::pwm::channel;
        if (bsp::pwm::set_pulse_width_us(timer, channel::ch1, 2000U) != pnxtypes::status::ok)
        {
            return;
        }
    }
    if (input.buttons.r1)
    {
        const auto& timer = bsp::peripherals::tim1;
        using bsp::pwm::channel;
        if (bsp::pwm::set_pulse_width_us(timer, channel::ch2, 1500U) != pnxtypes::status::ok)
        {
            return;
        }
    }
    else if (input.buttons.r2)
    {
        const auto& timer = bsp::peripherals::tim1;
        using bsp::pwm::channel;
        if (bsp::pwm::set_pulse_width_us(timer, channel::ch2, 2000U) != pnxtypes::status::ok)
        {
            return;
        }
    } */
    if (input.buttons.circle)
    {
        exchange.start(HAL_GetTick());
    }
    static bool triangle_was_pressed = false;
    const bool triangle_pressed = input.buttons.triangle;

    if (triangle_pressed && !triangle_was_pressed)
    {
        current_mode = current_mode == mode::control ? mode::self_moving : mode::control;
    }

    triangle_was_pressed = triangle_pressed;
}

class ps2_receiver
{
private:
    uint8_t tx[remotes::ps2::frame_size]{};
    uint8_t rx[remotes::ps2::frame_size]{};
    remotes::ps2::spi gamepad{user_config::ps2_spi, user_config::ps2_cs, tx, rx};
    remotes::ps2::sample input{};
    remotes::ps2::frame raw{};

public:
    bool init()
    {
        return gamepad.init() == pnxtypes::status::ok;
    }

    bool read_valid()
    {
        return gamepad.read_sync(raw, remote_delay_gap) == pnxtypes::status::ok &&
               remotes::ps2::decode(raw, input) == pnxtypes::status::ok;
    }

    auto get_input() const
    {
        return input;
    }
};

static void remote_entry(ULONG argument)
{

    // using remotes;
    ps2_receiver receiver;
    if (!receiver.init())
    {
        return;
    }
    while (true)
    {
        // one_motor_test
        /*if (receiver.read_valid())
        {

            const auto input = receiver.get_input();
            if (input.buttons.circle)
            {
                motor_control::update_one(HAL_GetTick() * 1000U, 1);
            }
            else
            {
                motor_control::update_one(HAL_GetTick() * 1000U, 0);
            }
        }
        else
        {
            motor_control::update_one(HAL_GetTick() * 1000U, 0);
        }*/
        // bsp::pwm::set_pulse_width_us(timer, channel::ch1, 1500U) != pnxtypes::status::ok
        chassis::velocity target = {};
        if (receiver.read_valid())
        {
            const auto input = receiver.get_input();
            handle_input_test(input);
            target = current_mode == mode::self_moving ? self_driving::target_speed()
                                                       : remote_mapping::target_speed(input);
            if (input.buttons.cross)
            {
                target = {};
            }
        }

        exchange.update(HAL_GetTick());
        motor_control::update_all(target, HAL_GetTick() * 1000U);
        tx_thread_sleep(remote_period_ticks);
    }
}

UINT remote_start()
{
    return tx_thread_create(&remote_thread, remote_name, remote_entry, 0, remote_stack,
        sizeof(remote_stack), 4, 4, TX_NO_TIME_SLICE, TX_AUTO_START);
}

static bool init_can()
{
    const bsp::can::config classic{bsp::can::handle::can1};
    const auto result = bsp::can::init(classic);
    if (result != pnxtypes::status::ok)
    {
        return false;
    }
    return true;
}

extern "C" void app_start()
{
    if (!vision::vision_init())
    {
        Error_Handler();
    }
    if (!auto_exchange::init())
    {
        Error_Handler();
    }
    if (rfid::init() != pnxtypes::status::ok)
    {
        Error_Handler();
    }
    if (!motor_control::register_all())
    {
        Error_Handler();
    }
    if (!init_can())
    {
        Error_Handler();
    }
    if (remote_start() != TX_SUCCESS)
    {
        Error_Handler();
    }
}
