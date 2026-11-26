#include "auto_exchange.hpp"

namespace auto_exchange
{
constexpr float desired_z_mm = 600.0f;
constexpr float kz = 0.1f, kx = 0.1f;

chassis::velocity target_speed()
{
    chassis::velocity target = {};
    const auto data = vision::read_latest();
    const uint32_t age_ms = HAL_GetTick() - data.received_ms;
    if (data.valid && age_ms <= 200)
    {
        float error_m = (data.z - desired_z_mm) / 1000.0f;
        target.vx = kz * error_m;
    }
    return target;
}
} // namespace auto_exchange