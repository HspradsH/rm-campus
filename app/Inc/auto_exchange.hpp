#pragma once
#include "chassis.hpp"
#include "exchange.hpp"

namespace auto_exchange
{
enum class stage
{
    idle,
    prepare,
    closing_initial,
    lift,
    forward,
    search,
    align,
    open,
    release,
    close,
    retreat,
    search_exit,
    align_exit,
    backward,
    fault
};

struct command
{
    chassis::velocity target;
    exchange::command servo_cmd;
};

void start_auto_exchange(uint32_t ms);
void cancel(uint32_t ms);
bool idle();
command update(uint32_t ms);
}; // namespace auto_exchange
