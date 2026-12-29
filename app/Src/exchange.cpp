#include "exchange.hpp"

namespace exchange
{
using bsp::pwm::channel;

// 每行位置为 {左脉宽, 右脉宽}，单位 µs。左右分别标定到相同的机构角度。
constexpr servo::config lift_config{
    channel::ch1, channel::ch2, {1372, 1560}, // 初始位置
    {1037, 1895},                             // 手动最低
    {1972, 960},                              // 手动最高
    {1372, 1560},                             // 自动最低
    {1932, 1000},                             // 自动最高
    {1424, 1508},                             // 隧道位置（暂用手动最低）
    200.0f,                                   // 手动速度（µs/s）
    400.0f                                    // 自动速度（µs/s）
};

constexpr servo::config shovel_config{
    channel::ch3, channel::ch4, {850, 2150}, // 初始位置
    {850, 2150},                             // 手动闭合
    {1400, 1600},                            // 手动张开
    {850, 2150},                             // 自动闭合
    {1400, 1600},                            // 自动张开
    {994, 2006},                             // 隧道位置（暂用全闭）
    200.0f,                                  // 手动速度（µs/s）
    2000.0f                                  // 自动速度（µs/s）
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
    // 两组一起启动，避免其中一组尚在执行其他动作时只收回另一组。
    if (cmd.lift == servo::motion::start_tunnel && cmd.shovel == servo::motion::start_tunnel &&
        (lift_busy() || shovel_busy() || failed()))
    {
        lift_arm.update(ms, servo::motion::hold);
        shovel.update(ms, servo::motion::hold);
        return;
    }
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
