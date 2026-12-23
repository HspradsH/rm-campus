#pragma once
#include "main.h"
#include "status.hpp"

namespace vision
{
struct sample
{
    uint8_t valid = 0x00;
    float x = 0.0f;
    float z = 0.0f;
    float ry = 0.0f;
    float vx = 0.0f;
    float vz = 0.0f;
    uint32_t received_ms = 0;
};

enum class mode : uint8_t
{
    idle = 0x00,        // 暂停上报目标数据
    box_marker = 0x01,  // 识别框标志
    exit_marker = 0x02, // 识别退出标志
};

bool vision_init();
bool valid(const sample& data, uint32_t ms);
sample read_latest();
pnxtypes::status send_mode(mode request_mode);
}; // namespace vision
