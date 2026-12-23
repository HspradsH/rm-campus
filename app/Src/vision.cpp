#include "vision.hpp"
#include "bsp_usart.hpp"
#include "crc.hpp"
#include "main.h"
#include "cmath"

namespace vision
{
static uint32_t cnt = 0;
static uint32_t correct = 0;
static uint8_t rx_buffer[64]{};
static void parse(const uint8_t* data, uint32_t size);
static void on_rx(bsp::usart::handle uart, uint8_t* data, uint32_t size);

constexpr uint32_t DATA_LENTH = 25;
uint32_t curlen = 0;
uint8_t buf[64]{};

static sample latest{};

sample read_latest()
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    const auto data = latest;
    TX_RESTORE
    return data;
}

bool valid(const sample& data, uint32_t ms)
{
    return (data.valid & 1) && ms - data.received_ms <= 200 && std::isfinite(data.x) &&
           std::isfinite(data.z) && std::isfinite(data.ry) && std::isfinite(data.vx) &&
           std::isfinite(data.vz);
}

bool vision_init()
{
    if (bsp::usart::init(bsp::peripherals::usart6) != pnxtypes::status::ok)
    {
        return false;
    }
    const auto result = bsp::usart::start_rx_to_idle(bsp::peripherals::usart6.instance,
        vision::rx_buffer, sizeof(vision::rx_buffer), sizeof(vision::rx_buffer),
        bsp::usart::rx_callback::bind<&vision::on_rx>());

    if (result != pnxtypes::status::ok)
    {
        return false;
    }
    return true;
}

static void clear_buf()
{
    for (uint32_t i = 0; i < curlen; i++)
    {
        buf[i] = 0;
    }
    curlen = 0;
}

static void restart_buf()
{
    for (uint32_t i = 1; i + 1 < curlen; i++)
    {
        if (buf[i] == 0xD2U && buf[i + 1] == 0x2DU)
        {
            for (uint32_t j = i; j < curlen; j++)
            {
                buf[j - i] = buf[j];
            }
            curlen -= i;
            return;
        }
    }
    if (buf[curlen - 1] == 0xD2U)
    {
        buf[0] = 0xD2U;
        curlen = 1;
    }
    else
    {
        clear_buf();
    }
}

static bool decode(const uint8_t* data, uint32_t length)
{
    if (!crc::verify_crc16_checksum(data, length))
    {
        cnt++;
        return false;
    }
    latest.valid = data[2];
    memcpy(&latest.x, data + 3, sizeof(float));
    memcpy(&latest.z, data + 7, sizeof(float));
    memcpy(&latest.ry, data + 11, sizeof(float));
    memcpy(&latest.vx, data + 15, sizeof(float));
    memcpy(&latest.vz, data + 19, sizeof(float));
    latest.received_ms = HAL_GetTick();
    cnt++;
    correct++;
    return true;
}

static void parse(const uint8_t* data, uint32_t size)
{
    uint32_t curpos = 0;
    while (curpos < size)
    {
        if (curlen == 0)
        {
            if (data[curpos] == 0xD2U)
            {
                buf[curlen++] = data[curpos];
            }
        }
        else if (curlen == 1)
        {
            if (data[curpos] == 0x2DU)
            {
                buf[curlen++] = data[curpos];
            }
            else
            {
                if (data[curpos] == 0xD2U)
                {
                    buf[0] = data[curpos];
                }
                else
                {
                    clear_buf();
                }
            }
        }
        else
        {
            buf[curlen++] = data[curpos];
            if (curlen == DATA_LENTH)
            {
                // 处理一帧数据
                if (decode(buf, DATA_LENTH))
                {
                    clear_buf();
                }
                else
                {
                    restart_buf();
                }
            }
        }
        curpos++;
    }
}

static void on_rx(bsp::usart::handle uart, uint8_t* data, uint32_t size)
{
    if (uart != bsp::usart::handle::usart6)
    {
        return;
    }
    parse(data, size);
}

pnxtypes::status send_mode(mode request_mode)
{
    uint8_t command[5] = {
        0xD2U,
        0x2DU,
        static_cast<uint8_t>(request_mode),
    };
    crc::append_crc16_checksum(command, 5);
    return bsp::usart::transmit(bsp::peripherals::usart6.instance, command, sizeof(command), 10U);
}
}; // namespace vision
