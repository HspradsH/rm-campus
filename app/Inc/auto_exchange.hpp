#pragma once
#include "vision.hpp"

namespace auto_exchange
{
enum class stage
{
    idle,
    lift_up,
    lift_down,
    open_shovel,
    close_shovel,
    fault
};

class lift_and_release
{
private:
    stage stage_ = stage::idle;
    uint32_t stage_start_ms = 0;
    void start_lift_up(uint32_t ms);
    void start_lift_down(uint32_t ms);
    void start_open_shovel(uint32_t ms);
    void start_close_shovel(uint32_t ms);
    void lift_up(uint32_t ms);
    void lift_down(uint32_t ms);
    void end_lift();

public:
    void start(uint32_t ms);
    void update(uint32_t ms);

    bool busy() const
    {
        return stage_ != stage::idle;
    }

    bool failed() const noexcept
    {
        return stage_ == stage::fault;
    }
};

bool init();

} // namespace auto_exchange
