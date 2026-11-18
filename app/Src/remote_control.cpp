#include "remote_control.hpp"
#include "ps2.hpp"
#include "user_config.hpp"
#include "main.h"
#include "led.hpp"

static TX_THREAD remote_thread;
alignas(8) static UCHAR remote_stack[2048];
static CHAR remote_name[] = "remote";
static constexpr ULONG remote_gap_ticks = 1;
static constexpr ULONG remote_period_ticks = 30;

void handle_remote(const remotes::ps2::sample& input)
{
    led::all_off();
    if (input.lx >= 0.5f)
    {
        led::on(led::color::red);
    }
    if (input.rx >= 0.5f)
    {
        led::on(led::color::blue);
    }
    if (input.lx <= -0.5f || input.rx <= -0.5f)
    {
        led::on(led::color::green);
    }
}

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

    auto result = gamepad.init();
    if (result != pnxtypes::status::ok)
    {
        return;
    }
    while (true)
    {
        result = gamepad.read_sync(raw, remote_delay_gap);
        if (result == pnxtypes::status::ok)
        {
            result = remotes::ps2::decode(raw, input);
        }
        if (result == pnxtypes::status::ok)
        {
            handle_remote(input);
        }
        else
        {
            input = {};
        }
        tx_thread_sleep(remote_period_ticks);
    }
}

UINT remote_start()
{
    return tx_thread_create(&remote_thread, remote_name, remote_entry, 0, remote_stack,
        sizeof(remote_stack), 4, 4, TX_NO_TIME_SLICE, TX_AUTO_START);
}

extern "C" void app_start()
{
    if (remote_start() != TX_SUCCESS)
    {
        Error_Handler();
    }
}
