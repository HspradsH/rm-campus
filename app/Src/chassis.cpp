#include "chassis.hpp"

namespace chassis
{
constexpr float half_wheelbase = 0.15f; // 前后轮中心距的一半，m
constexpr float half_track = 0.12f;     // 左右轮中心距的一半，m
constexpr float radius = half_wheelbase + half_track;
constexpr float wheel_radius = 0.05f; // 轮子半径，m

wheel_speeds inverse_kinematics(const velocity& target)
{
    wheel_speeds result;
    result.front_left = (target.vx - target.vy - target.vw * radius) / wheel_radius;  // 0
    result.rear_left = (target.vx + target.vy - target.vw * radius) / wheel_radius;   // 1
    result.rear_right = (target.vx - target.vy + target.vw * radius) / wheel_radius;  // 2
    result.front_right = (target.vx + target.vy + target.vw * radius) / wheel_radius; // 3
    return result;
}
} // namespace chassis