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
constexpr uint32_t forward_ms = 1000; // 200mm

// 搜索
constexpr float search_speed = 0.2f;
constexpr uint32_t search_ms = 7000; // 1400mm

// 视觉对准
constexpr float x_tolerance = 20.0f;   // mm
constexpr float z_tolerance = 20.0f;   // mm
constexpr float yaw_tolerance = 0.10f; // rad

constexpr uint32_t stable_ms = 500;
constexpr uint32_t lost_timeout_ms = 300;
constexpr uint32_t release_ms = 1000; // 铲子完全打开后等待落料

// 闭铲后退离兑换框
constexpr float retreat_speed = 0.2f;
constexpr uint32_t retreat_ms = 1000; // 200mm

// 退出
constexpr float exit_search_speed = 0.15f;
constexpr uint32_t exit_timeout_ms = 12000; // 搜索和对准共用，丢失重搜不延长

constexpr float backward_speed = 0.2f;
constexpr uint32_t backward_timeout_ms = 2000; // 400mm

constexpr uint32_t exchange_timeout_ms = 60000;

stage stage_ = stage::idle;
int8_t search_direction = -1;
uint32_t start_ms = 0U, stage_start_ms = 0U;
uint32_t last_valid_ms = 0U, aligned_ms = 0U;
uint32_t exit_mode_ms = 0U, exit_start_ms = 0U;
bool timing_alignment = false;
bool remote_locked = false;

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
                enter_stage(stage::search, ms);
                search_direction = -1;
                output.target = {0.0, search_direction * search_speed, 0.0f};
            }
            else
            {
                output.target = {forward_speed, 0.0f, 0.0f};
            }
            break;
        }
        case stage::search:
        {
            if (!valid)
            {
                if (ms - stage_start_ms >= search_ms)
                {
                    enter_stage(stage::search, ms);
                    search_direction *= -1;
                }
                output.target.vy = search_direction * search_speed;
                break;
            }
            enter_stage(stage::align, ms);
            // 首次发现目标的这一帧也参与计时和控制。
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
                    enter_stage(stage::search, ms);
                    output.target.vy = search_direction * search_speed;
                }
                break;
            }

            if (data.x > 10.0f)
            {
                search_direction = -1; // 目标在右侧
            }
            else if (data.x < -10.0f)
            {
                search_direction = 1; // 目标在左侧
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
                enter_stage(stage::close, ms);
                output.servo_cmd.shovel = servo::motion::start_down;
            }
            break;
        }
        case stage::close:
        {
            if (!exchange::shovel_busy())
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

    // 按切换后的阶段输出速度，开铲当帧继续跟随，关铲完成当帧停止跟随。
    if (stage_ == stage::align || stage_ == stage::open || stage_ == stage::release ||
        stage_ == stage::close || stage_ == stage::align_exit)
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
