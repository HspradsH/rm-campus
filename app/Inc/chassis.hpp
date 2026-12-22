#pragma once

namespace chassis
{
struct wheel_speeds
{
    float front_left = 0.0f;
    float rear_left = 0.0f;
    float rear_right = 0.0f;
    float front_right = 0.0f;
};

struct velocity
{
    float vx = 0.0f;
    float vy = 0.0f;
    float vw = 0.0f;
};

wheel_speeds inverse_kinematics(const velocity& target);
velocity forward_kinematics(const wheel_speeds& feedback);
} // namespace chassis