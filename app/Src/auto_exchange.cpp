#include "auto_exchange.hpp"
#include "chassis.hpp"
#include "exchange.hpp"
#include "vision.hpp"
#include "self_driving.hpp"
#include "remoter.hpp"
#include "led.hpp"
#include <cmath>

namespace auto_exchange
{

// 前进
constexpr float forward_speed = 0.2f;
constexpr uint32_t forward_ms = 3500; // 700mm

// 左移到等待位置，首次从入口出发，重试从丢框位置出发。正 vy 向左。
constexpr float move_left_speed = 0.3f;   // m/s
constexpr uint32_t move_left_ms = 2000;   // 600mm
constexpr float return_left_speed = 0.5f; // m/s
constexpr uint32_t return_left_ms = 2100; // 1050mm

// 停车后判断兑换框运动方向，视觉 x 向右为正。
constexpr uint32_t wait_settle_ms = 120;
constexpr uint32_t direction_max_gap_ms = 80;
constexpr float right_step_mm = 3.0f;
constexpr unsigned right_steps_required = 2;

// 视觉对准
constexpr float x_tolerance = 40.0f;   // mm
constexpr float z_tolerance = 20.0f;   // mm
constexpr float yaw_tolerance = 0.50f; // rad

constexpr uint32_t stable_ms = 300;
constexpr uint32_t lost_timeout_ms = 300;
constexpr uint32_t release_ms = 1000; // 铲子完全打开后等待落料

// 落料后保持开铲，退离兑换框
constexpr float retreat_speed = 0.4f;
constexpr uint32_t retreat_ms = 1000; // 400mm

// 退出
constexpr float exit_search_speed = 0.15f;
constexpr uint32_t exit_timeout_ms = 12000; // 搜索和对准共用，丢失重搜不延长

constexpr float backward_speed = 0.15f;
constexpr uint32_t backward_timeout_ms = 5000; // 750mm

constexpr uint32_t exchange_timeout_ms = 60000;

stage stage_ = stage::idle;
uint32_t start_ms = 0U, stage_start_ms = 0U;
uint32_t last_valid_ms = 0U, aligned_ms = 0U;
uint32_t exit_mode_ms = 0U, exit_start_ms = 0U;
bool timing_alignment = false;
bool remote_locked = false;
uint32_t previous_frame_ms = 0;
float previous_x_mm = 0.0f;
unsigned right_steps = 0;
bool have_previous_frame = false;

void enter_stage(stage next, uint32_t ms)
{
    if (next == stage::fault && stage_ != stage::fault)
    {
        led::on(led::color::red);
    }
    else if (stage_ == stage::fault && next != stage::fault)
    {
        led::all_off();
    }

    stage_start_ms = ms;
    stage_ = next;
    timing_alignment = false;
    have_previous_frame = false;
    right_steps = 0;
}

void start_auto_exchange(uint32_t ms)
{
    start_ms = ms;
    remote_locked = !remotes::enabled();
    self_driving::reset();
    if (vision::send_mode(vision::mode::box_marker) != pnxtypes::status::ok)
    {
        enter_stage(stage::fault, ms);
        return;
    }
    enter_stage(stage::prepare, ms);
}

void cancel(uint32_t ms)
{
    remote_locked = false;
    self_driving::reset();
    enter_stage(stage::idle, ms);
}

bool idle()
{
    return stage_ == stage::idle;
}

static bool moving_right(const vision::sample& data)
{
    const uint32_t gap = data.received_ms - previous_frame_ms;
    if (have_previous_frame && gap == 0)
    {
        return false; // 控制周期比视觉帧周期短，同一帧只判断一次。
    }
    if (have_previous_frame && gap <= direction_max_gap_ms &&
        data.x - previous_x_mm >= right_step_mm)
    {
        ++right_steps;
    }
    else
    {
        right_steps = 0;
    }
    previous_frame_ms = data.received_ms;
    previous_x_mm = data.x;
    have_previous_frame = true;
    return right_steps >= right_steps_required;
}

static bool aligned_stable(const vision::sample& data, bool exiting)
{
    const bool aligned = std::fabs(data.x) < x_tolerance && std::fabs(data.ry) < yaw_tolerance &&
                         (exiting || std::fabs(data.z - self_driving::desired_z_mm) < z_tolerance);
    if (!aligned)
    {
        timing_alignment = false;
        return false;
    }
    if (!timing_alignment)
    {
        aligned_ms = data.received_ms;
        timing_alignment = true;
    }
    return data.received_ms - aligned_ms >= stable_ms;
}

command update(uint32_t ms)
{
    command output{};
    if (stage_ == stage::idle)
    {
        return output;
    }
    // 只响应遥控由禁用到恢复的变化，允许遥控未锁定时单独调试状态机。
    if (!remotes::enabled())
    {
        remote_locked = true;
    }
    else if (remote_locked)
    {
        cancel(ms);
        // 恢复遥控时保持当前指令位置，降臂由操作手控制。
        output.servo_cmd = {servo::motion::cancel, servo::motion::cancel};
        return output;
    }

    if (stage_ == stage::fault)
    {
        return output;
    }
    const bool exiting = stage_ == stage::search_exit || stage_ == stage::align_exit;
    if (exchange::failed() || ms - start_ms >= exchange_timeout_ms ||
        (exiting && ms - exit_start_ms >= exit_timeout_ms))
    {
        self_driving::reset();
        enter_stage(stage::fault, ms);
        output.servo_cmd = {servo::motion::cancel, servo::motion::cancel};
        return output;
    }

    const auto data = vision::read_latest();
    // 退出时只接收切换识别模式后到达的新帧，不能复用兑换框缓存。
    const bool valid =
        vision::valid(data, ms) && (!exiting || ms - data.received_ms < ms - exit_mode_ms);
    switch (stage_)
    {

        case stage::idle:
            break;
        case stage::prepare:
            output.servo_cmd.shovel = servo::motion::start_down;
            enter_stage(stage::closing_initial, ms);
            break;
        case stage::closing_initial:
            if (!exchange::shovel_busy())
            {
                output.servo_cmd.lift = servo::motion::start_up;
                enter_stage(stage::lift, ms);
            }
            break;
        case stage::lift:
        {
            if (!exchange::lift_busy())
            {
                enter_stage(stage::forward, ms);
                output.target = {forward_speed, 0.0f, 0.0f};
            }
            break;
        }
        case stage::forward:
        {
            if (ms - stage_start_ms >= forward_ms)
            {
                enter_stage(stage::move_left, ms);
                output.target.vy = move_left_speed;
            }
            else
            {
                output.target = {forward_speed, 0.0f, 0.0f};
            }
            break;
        }
        case stage::move_left:
        case stage::return_left:
        {
            const bool initial = stage_ == stage::move_left;
            if (ms - stage_start_ms >= (initial ? move_left_ms : return_left_ms))
            {
                enter_stage(stage::wait_target, ms);
            }
            else
            {
                output.target.vy = initial ? move_left_speed : return_left_speed;
            }
            break;
        }
        case stage::wait_target:
        {
            const uint32_t elapsed = ms - stage_start_ms;
            if (!valid || elapsed < wait_settle_ms ||
                ms - data.received_ms > elapsed - wait_settle_ms)
            {
                have_previous_frame = false;
                right_steps = 0;
                break;
            }
            if (!moving_right(data))
            {
                break;
            }
            enter_stage(stage::align, ms);
            // 确认右移的这一帧也参与计时和控制。
            [[fallthrough]];
        }
        case stage::align:
        {
            if (!valid)
            {
                timing_alignment = false;
                if (ms - last_valid_ms >= lost_timeout_ms)
                {
                    self_driving::reset();
                    enter_stage(stage::return_left, ms);
                    output.target.vy = return_left_speed;
                }
                break;
            }

            if (aligned_stable(data, false))
            {
                enter_stage(stage::open, ms);
                output.servo_cmd.shovel = servo::motion::start_up;
            }
            break;
        }
        case stage::open:
        {
            if (!exchange::shovel_busy())
            {
                enter_stage(stage::release, ms);
            }
            break;
        }
        case stage::release:
        {
            if (ms - stage_start_ms >= release_ms)
            {
                self_driving::reset();
                if (vision::send_mode(vision::mode::exit_marker) != pnxtypes::status::ok)
                {
                    enter_stage(stage::fault, ms);
                    break;
                }
                exit_mode_ms = ms;
                enter_stage(stage::retreat, ms);
                output.target.vx = -retreat_speed;
            }
            break;
        }
        case stage::retreat:
        {
            if (ms - stage_start_ms < retreat_ms)
            {
                output.target.vx = -retreat_speed;
            }
            else
            {
                exit_start_ms = ms;
                enter_stage(stage::search_exit, ms);
            }
            break;
        }
        case stage::search_exit:
        {
            if (!valid)
            {
                output.target.vy = -exit_search_speed;
                break;
            }
            enter_stage(stage::align_exit, ms);
            [[fallthrough]];
        }
        case stage::align_exit:
        {
            if (!valid)
            {
                timing_alignment = false;
                if (ms - last_valid_ms >= lost_timeout_ms)
                {
                    self_driving::reset();
                    enter_stage(stage::search_exit, ms);
                    output.target.vy = -exit_search_speed;
                }
                break;
            }
            if (aligned_stable(data, true))
            {
                self_driving::reset();
                enter_stage(stage::backward, ms);
                output.target.vx = -backward_speed;
            }
            break;
        }
        case stage::backward:
        {
            if (ms - stage_start_ms >= backward_timeout_ms)
            {
                enter_stage(stage::fault, ms);
                break;
            }
            output.target.vx = -backward_speed;
            break;
        }
        case stage::fault:
            break;
    }

    // 开铲和等待落料期间继续跟随，开始后退时停止跟随。
    if (stage_ == stage::align || stage_ == stage::open || stage_ == stage::release ||
        stage_ == stage::align_exit)
    {
        if (valid)
        {
            last_valid_ms = data.received_ms;
            output.target = stage_ == stage::align_exit ? self_driving::exit_speed(data)
                                                        : self_driving::target_speed(data);
        }
        else
        {
            self_driving::reset();
        }
    }
    return output;
}
}; // namespace auto_exchange
