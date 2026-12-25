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
#include "exchange.hpp"
#include "auto_exchange.hpp"
#include "remoter.hpp"
#include "self_driving.hpp"
#include "bmi088.hpp"
#include "attitude.hpp"

static TX_THREAD remote_thread;
alignas(8) static UCHAR remote_stack[2048];
static CHAR remote_name[] = "remote";
static constexpr ULONG remote_gap_ticks = 1;
static constexpr ULONG remote_period_ticks = 10;

static void remote_delay_gap()
{
    // 当前 1000 tick/s，保留实测有效的约 1 ms 间隔。
    tx_thread_sleep(remote_gap_ticks);
}

enum class mode
{
    control,
    follow,
    automatic
};

mode current_mode = mode::control;

static imu::attitude::output imu_output;
imu::attitude::state state{};

bool yaw_initialized = false;
control::pid total_yaw_pid(5.0f, 0.0f, 0.0f, 1.5f, 0.0f);

static auto_exchange::command control_command(const remotes::ps2::sample& input, bool valid,
    uint32_t ms)
{
    using remote_mapping::action;
    static uint32_t last_input_ms = 0;
    static uint32_t follow_start_ms = 0;
    static bool last_enabled = true;
    constexpr uint32_t input_timeout_ms = 200;
    const bool enabled = remotes::enabled();
    const bool readable = enabled && valid;
    remote_mapping::command mapped{};
    if (readable)
    {
        mapped = remote_mapping::parse(input, current_mode == mode::automatic);
        last_input_ms = ms;
    }

    auto_exchange::command output{};
    const bool lost = enabled && !valid && ms - last_input_ms >= input_timeout_ms;
    const bool cancel = lost || mapped.request == action::cancel;
    mode next = current_mode;
    if (last_enabled && !enabled)
    {
        next = mode::automatic;
    }
    else if (cancel)
    {
        next = mode::control;
    }
    else if (mapped.request == action::toggle_follow)
    {
        next = current_mode == mode::follow ? mode::control : mode::follow;
    }
    else if (mapped.request == action::toggle_exchange)
    {
        next = current_mode == mode::automatic ? mode::control : mode::automatic;
    }
    last_enabled = enabled;
    output.servo_cmd = mapped.servo_cmd;
    if (cancel || next != current_mode)
    {
        const bool leaving_auto = current_mode == mode::automatic;
        const bool leaving_follow = current_mode == mode::follow;
        if (leaving_auto || leaving_follow)
        {
            auto_exchange::cancel(ms);
            if (next == mode::control)
            {
                vision::send_mode(vision::mode::idle);
            }
        }
        current_mode = next;
        yaw_initialized = false;
        if (next == mode::automatic)
        {
            auto_exchange::start_auto_exchange(ms);
        }
        else if (next == mode::follow)
        {
            self_driving::reset();
            follow_start_ms = ms;
            if (vision::send_mode(vision::mode::box_marker) != pnxtypes::status::ok)
            {
                current_mode = mode::control;
            }
        }
        if (cancel || leaving_auto || next == mode::automatic)
        {
            output.servo_cmd = {servo::motion::cancel, servo::motion::cancel};
        }
        return output;
    }
    // 编码器速度独立于视觉更新，丢失目标时也能观察底盘运动。
    if (current_mode == mode::follow || current_mode == mode::automatic)
    {
        self_driving::actual = motor_control::get_velocity();
    }
    if (current_mode == mode::automatic)
    {
        output = auto_exchange::update(ms);
        if (auto_exchange::idle())
        {
            current_mode = mode::control;
            vision::send_mode(vision::mode::idle);
        }
    }
    else if (readable && current_mode == mode::follow)
    {
        const auto data = vision::read_latest();
        if (vision::valid(data, ms) && ms - data.received_ms < ms - follow_start_ms)
        {
            output.target = self_driving::target_speed(data);
        }
        else
        {
            self_driving::reset();
        }
        // output.target = mapped.target;
    }
    else if (readable)
    {
        output.target = mapped.target;
    }
    if (enabled && (!valid || mapped.stop_chassis))
    {
        output.target = {};
    }
    return output;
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

control::pid yaw_rate_pid(2.0f, 0.05f, 0.0f, 3.0f, 1.0f);

void update_total_yaw(chassis::velocity& target, uint32_t ms)
{
    if (current_mode == mode::control)
    {
        yaw_initialized = false;
        total_yaw_pid.clear();
        return;
    }
    if (!state.online || state.stage != imu::attitude::phase::running ||
        ms - state.received_ms > 50U || !std::isfinite(state.total_yaw))
    {
        yaw_initialized = false;
        total_yaw_pid.clear();
        return;
    }
    if (!yaw_initialized)
    {
        yaw_initialized = true;
        total_yaw_pid.reset_state(state.total_yaw, state.total_yaw);
    }
    if (target.vx == 0.0f && target.vy == 0.0f && target.vw == 0.0f)
    {
        return;
    }
    total_yaw_pid.fdb = state.total_yaw;
    total_yaw_pid.update();
    target.vw += total_yaw_pid.result;
    target.vw = math::limit_abs(target.vw, 5.0f);
}

void update_yaw_rate(chassis::velocity& target, uint32_t ms)
{
    if (target.vx == 0.0f && target.vy == 0.0f && target.vw == 0.0f)
    {
        yaw_rate_pid.clear();
        return;
    }
    if (!state.online || state.stage != imu::attitude::phase::running ||
        ms - state.received_ms > 50U || !std::isfinite(state.gyro.z))
    {
        yaw_rate_pid.clear();
        return;
    }
    yaw_rate_pid.ref = target.vw;
    yaw_rate_pid.fdb = state.gyro.z;
    yaw_rate_pid.update();
    target.vw += yaw_rate_pid.result;
    target.vw = math::limit_abs(target.vw, 5.0f);
}

static void remote_entry(ULONG argument)
{

    // using remotes;
    ps2_receiver receiver;
    if (!receiver.init())
    {
        return;
    }
    auto sub = imu_output.subscribe();
    while (true)
    {
        if (sub.valid())
        {
            sub.read(state);
        }
        const bool valid = receiver.read_valid();
        const uint32_t ms = HAL_GetTick();
        auto output = control_command(receiver.get_input(), valid, ms);
        update_total_yaw(output.target, ms);
        update_yaw_rate(output.target, ms);
        exchange::update(ms, output.servo_cmd);
        motor_control::update_all(output.target, ms * 1000U);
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
    if (!exchange::init())
    {
        Error_Handler();
    }
    if (imu::start_bmi088(imu_output) != pnxtypes::status::ok)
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
