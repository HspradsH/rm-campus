#include "chassis.hpp"

namespace chassis
{
constexpr float half_wheelbase = 0.249f * 0.5; // 前后轮中心距的一半，m
constexpr float half_track = 0.345f * 0.5;     // 左右轮中心距的一半，m
// 车头朝上俯视，前排滚子是 / \，后排是 \ /。
// constexpr float yaw_lever_arm = half_track - half_wheelbase;
constexpr float yaw_lever_arm = 0.160f;
constexpr float wheel_radius = 0.077f * 0.5f; // 轮子半径，m

wheel_speeds inverse_kinematics(const velocity& target)
{
    wheel_speeds result;
    result.front_left = (target.vx + target.vy - target.vw * yaw_lever_arm) / wheel_radius;   // 0
    result.rear_left = (target.vx - target.vy - target.vw * yaw_lever_arm) / wheel_radius;    // 1
    result.rear_right = -(target.vx + target.vy + target.vw * yaw_lever_arm) / wheel_radius;  // 2
    result.front_right = -(target.vx - target.vy + target.vw * yaw_lever_arm) / wheel_radius; // 3
    return result;
}

velocity forward_kinematics(const wheel_speeds& feedback)
{
    velocity result;
    result.vx =
        (feedback.front_left + feedback.rear_left - feedback.rear_right - feedback.front_right) /
        4 * wheel_radius;
    result.vy =
        (feedback.front_left - feedback.rear_left - feedback.rear_right + feedback.front_right) /
        4 * wheel_radius;
    result.vw =
        (-feedback.front_left - feedback.rear_left - feedback.rear_right - feedback.front_right) /
        4 * wheel_radius / yaw_lever_arm;
    return result;
}
} // namespace chassis
