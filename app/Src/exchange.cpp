#include "exchange.hpp"

namespace exchange
{
using bsp::pwm::channel;

// 每行位置为 {左脉宽, 右脉宽}，单位 µs。左右分别标定到相同的机构角度。
constexpr servo::config lift_config{
    channel::ch1, channel::ch2, {1285, 1610}, // 初始位置
    {1000, 1895},                             // 手动最低
    {1885, 1010},                             // 手动最高
    {1285, 1610},                             // 自动最低
    {1885, 1010},                             // 自动最高
    100.0f,                                   // 手动速度（µs/s）
    100.0f                                    // 自动速度（µs/s）
};

constexpr servo::config shovel_config{
    channel::ch3, channel::ch4, {2000, 2000}, // 初始位置
    {2000, 2000},                             // 手动闭合
    {1000, 1000},                             // 手动张开
    {2000, 2000},                             // 自动闭合
    {1000, 1000},                             // 自动张开
    200.0f,                                   // 手动速度（µs/s）
    500.0f                                    // 自动速度（µs/s）
};

static servo::pair lift_arm(lift_config);
static servo::pair shovel(shovel_config);

bool init()
{
    // 先装载全部四路初值，再启动共用的 TIM1。
    const auto timer = bsp::peripherals::tim1.instance;
    if (!lift_arm.init() || !shovel.init())
    {
        return false;
    }
    auto* htim = bsp::peripherals::tim_handle(timer);
    if (HAL_TIM_GenerateEvent(htim, TIM_EVENTSOURCE_UPDATE) != HAL_OK)
    {
        return false;
    }

    constexpr channel outputs[]{lift_config.left_channel, lift_config.right_channel,
        shovel_config.left_channel, shovel_config.right_channel};
    for (const auto output : outputs)
    {
        if (bsp::pwm::start(timer, output) != pnxtypes::status::ok)
        {
            return false;
        }
    }
    return true;
}

void update(uint32_t ms, const command& cmd)
{
    lift_arm.update(ms, cmd.lift);
    shovel.update(ms, cmd.shovel);
}

bool lift_busy()
{
    return lift_arm.busy();
}

bool shovel_busy()
{
    return shovel.busy();
}

bool failed()
{
    return lift_arm.failed() || shovel.failed();
}
} // namespace exchange
