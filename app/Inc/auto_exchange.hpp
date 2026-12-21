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

enum class lift_motion
{
    hold,
    up,
    down
};

enum class shovel_motion
{
    hold,
    open,
    close,
};

class lift_and_release
{
private:
    stage stage_ = stage::idle;
    uint32_t lst_upd_ms = 0;
    uint32_t stage_start_ms = 0;
    float lift_cur_pos = 0.0f;
    float shovel_cur_pos = 0.0f;
    void start_lift_up(uint32_t ms);
    void start_lift_down(uint32_t ms);
    void start_open_shovel(uint32_t ms);
    void start_close_shovel(uint32_t ms);
    void lift_up(uint32_t ms);
    void lift_down(uint32_t ms);
    void end_lift();
    bool set_pos();

public:
    void start(uint32_t ms);
    void update(uint32_t ms, lift_motion motion, shovel_motion status);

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
