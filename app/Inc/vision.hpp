#pragma once
#include "main.h"

namespace vision
{
struct sample
{
    bool valid = false;
    float x = 0.0f;
    float z = 0.0f;
    float ry = 0.0f;
    float vx = 0.0f;
    float vz = 0.0f;
    uint32_t received_ms = 0;
};

void vision_init();
sample read_latest();
}; // namespace vision
