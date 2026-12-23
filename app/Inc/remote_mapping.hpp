#pragma once
#include "chassis.hpp"
#include "exchange.hpp"
#include "ps2.hpp"

namespace remote_mapping
{
enum class action
{
    none,
    toggle_follow,
    toggle_exchange,
    cancel
};

struct command
{
    action request = action::none;
    bool stop_chassis = false;
    chassis::velocity target{};
    exchange::command servo_cmd{};
};

// 每个允许遥控的有效帧调用一次，保留按键边沿和组合键状态。
command parse(const remotes::ps2::sample& input, bool exchange_active);
} // namespace remote_mapping
