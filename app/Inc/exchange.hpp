#pragma once
#include "servo_pair.hpp"

namespace exchange
{
struct command
{
    servo::motion lift = servo::motion::hold;
    servo::motion shovel = servo::motion::hold;
};

bool init();
void update(uint32_t ms, const command& cmd);
bool lift_busy();
bool shovel_busy();
bool failed();
} // namespace exchange
