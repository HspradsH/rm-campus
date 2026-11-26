#pragma once
#include "chassis.hpp"
#include "ps2.hpp"

namespace remote_mapping
{
chassis::velocity target_speed(const remotes::ps2::sample& input);
} // namespace remote_mapping