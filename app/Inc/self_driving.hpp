#pragma once
#include "chassis.hpp"
#include "vision.hpp"

namespace self_driving
{
inline constexpr float desired_z_mm = 155.0f;
extern chassis::velocity actual;

void reset();
chassis::velocity target_speed(const vision::sample& data);
chassis::velocity exit_speed(const vision::sample& data);
}; // namespace self_driving
