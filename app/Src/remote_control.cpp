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

static void remote_entry(ULONG argument)
{

    // using remotes;
    uint8_t tx[remotes::ps2::frame_size]{};
    uint8_t rx[remotes::ps2::frame_size]{};
    remotes::ps2::spi gamepad{user_config::ps2_spi, user_config::ps2_cs, tx, rx};
    remotes::ps2::sample input{};
    remotes::ps2::frame raw{};

    if (gamepad.init() != pnxtypes::status::ok)
    {
        return;
    }
    while (true)
    {
        chassis::velocity target = {};
        if (gamepad.read_sync(raw, remote_delay_gap) == pnxtypes::status::ok &&
            remotes::ps2::decode(raw, input) == pnxtypes::status::ok)
        {
            target = remote_mapping::target_speed(input);
        }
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
