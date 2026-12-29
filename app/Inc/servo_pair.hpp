#pragma once
#include "bsp_pwm.hpp"

namespace servo
{
enum class motion
{
    hold,
    up,
    down,
    start_up,
    start_down,
    start_tunnel,
    cancel
};

enum class stage
{
    idle,
    moving,
    fault
};

// 左右舵机的脉宽（µs）。内部保留小数，写入 PWM 时取整。
struct position
{
    float left;
    float right;
};

struct config
{
    bsp::pwm::channel left_channel;
    bsp::pwm::channel right_channel;

    // min/max 表示机构动作的两端，左右脉宽可独立标定。
    position initial;
    position manual_min;
    position manual_max;
    position auto_min;
    position auto_max;
    position tunnel;

    // 行程较长一侧的速度（µs/s），另一侧按行程比例跟随。
    float manual_speed;
    float auto_speed;
};

class pair
{
public:
    explicit pair(const config& cfg);
    bool init();
    void update(uint32_t ms, motion cmd);

    bool busy() const
    {
        return stage_ == stage::moving;
    }

    bool failed() const
    {
        return stage_ == stage::fault;
    }

private:
    config cfg_;
    stage stage_ = stage::idle;
    position cur_pos_;
    position target_pos_;
    uint32_t last_update_ms_ = 0;
    bool has_timestamp_ = false;

    bool set_pos(position pos);
};
} // namespace servo
