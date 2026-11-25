/**
 * @file    imu_protocol.cpp
 * @brief   协议 v1 编解码实现（纯 float 就近取整 + 直接操作 G4 硬件 CRC 寄存器）。
 */

#include "imu_protocol.h"

#include <cmath>

#include "main.h"

namespace imu_module
{
namespace protocol
{

void crc16_hw_init()
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;
    (void)RCC->AHB1ENR;

    CRC->POL  = 0x00001021U;
    CRC->INIT = 0x0000FFFFU;
    /* 16-bit 多项式 + 输入按字节位反转 + 输出位反转 + 复位加载 INIT */
    CRC->CR = CRC_CR_POLYSIZE_0 | CRC_CR_REV_IN_0 | CRC_CR_REV_OUT | CRC_CR_RESET;
}

uint16_t crc16_hw(const uint8_t *data, std::size_t len)
{
    if ((RCC->AHB1ENR & RCC_AHB1ENR_CRCEN) == 0U)
    {
        crc16_hw_init();
    }
    else
    {
        CRC->CR |= CRC_CR_RESET;
    }

    for (std::size_t i = 0U; i < len; ++i)
    {
        *reinterpret_cast<volatile uint8_t *>(&CRC->DR) = data[i];
    }
    return static_cast<uint16_t>(CRC->DR & 0xFFFFU);
}

int32_t round_clamp(float value, int32_t low, int32_t high)
{
    if (!std::isfinite(value))
    {
        return 0;
    }
    if (value >= static_cast<float>(high))
    {
        return high;
    }
    if (value <= static_cast<float>(low))
    {
        return low;
    }
    /* 不调用 std::lroundf()，避免拉入 newlib 双精度舍入链路（约 12 KB Flash）。 */
    return static_cast<int32_t>((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

uint32_t can_base_id(uint8_t node_id)
{
    const uint8_t node = static_cast<uint8_t>(node_id & kNodeIdMax);
    return kCanBaseId + static_cast<uint32_t>(node) * kCanIdStep;
}

uint32_t can_cmd_rx_id(uint8_t node_id)
{
    return can_base_id(node_id) + kCanCmdRxOffset;
}

uint32_t can_cmd_tx_id(uint8_t node_id)
{
    return can_base_id(node_id) + kCanCmdTxOffset;
}

payload_t encode_payload(const imu_snapshot_t &snapshot)
{
    payload_t payload{};
    const imu_publish_params_t &pm = snapshot.params;

    if (snapshot.valid)
    {
        for (uint8_t i = 0U; i < 4U; ++i)
        {
            payload.word[i] = static_cast<int16_t>(
                round_clamp(snapshot.quat[i] * kQuatScale, kRawClampMin, kRawClampMax));
        }
    }

    for (uint8_t i = 0U; i < 3U; ++i)
    {
        const float installed = snapshot.accel[pm.inv_idx[i]];
        const float device    = pm.inv_neg[i] ? -installed : installed;
        payload.word[4U + i] = static_cast<int16_t>(
            round_clamp(device / kAccMps2PerLsb, kRawClampMin, kRawClampMax));
    }

    for (uint8_t i = 0U; i < 3U; ++i)
    {
        const float installed = snapshot.gyro[pm.inv_idx[i]];
        const float device    = pm.inv_neg[i] ? -installed : installed;
        payload.word[7U + i] = static_cast<int16_t>(
            round_clamp(device / kGyroRpsPerLsb, kRawClampMin, kRawClampMax));
    }

    return payload;
}

namespace
{

std::size_t finish_uart_packet(std::size_t payload_len, uint8_t *out)
{
    out[0] = kUartSync0;
    out[1] = kUartSync1;
    out[2] = static_cast<uint8_t>(payload_len & 0xFFU);
    out[3] = static_cast<uint8_t>((payload_len >> 8U) & 0xFFU);

    const std::size_t crc_offset = 4U + payload_len;
    const uint16_t    crc        = crc16_hw(out, crc_offset);
    out[crc_offset]              = static_cast<uint8_t>(crc & 0xFFU);
    out[crc_offset + 1U]         = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
    return crc_offset + 2U;
}

} // namespace

std::size_t encode_uart_frame(const payload_t &payload, uint8_t out[kUartFrameSize])
{
    out[4] = static_cast<uint8_t>(payload.seq & 0xFFU);
    out[5] = static_cast<uint8_t>((payload.seq >> 8U) & 0xFFU);
    for (std::size_t i = 0U; i < 10U; ++i)
    {
        const uint16_t value  = static_cast<uint16_t>(payload.word[i]);
        out[6U + 2U * i]      = static_cast<uint8_t>(value & 0xFFU);
        out[6U + 2U * i + 1U] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
    }
    return finish_uart_packet(kPayloadSize, out);
}

std::size_t encode_uart_cmd_frame(const uint8_t cmd[kUartCmdPayloadSize],
                                  uint8_t out[kUartCmdFrameSize])
{
    for (std::size_t i = 0U; i < kUartCmdPayloadSize; ++i)
    {
        out[4U + i] = cmd[i];
    }
    return finish_uart_packet(kUartCmdPayloadSize, out);
}

void encode_can_frames(uint8_t node_id, const payload_t &payload,
                       can_frame_t out[kCanFrameCount])
{
    const uint32_t base = can_base_id(node_id);

    out[0].id = base + 0U;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        const uint16_t value     = static_cast<uint16_t>(payload.word[i]);
        out[0].data[2U * i]      = static_cast<uint8_t>(value & 0xFFU);
        out[0].data[2U * i + 1U] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
    }

    for (uint8_t frame = 0U; frame < 2U; ++frame)
    {
        out[frame + 1U].id      = base + frame + 1U;
        out[frame + 1U].data[0] = static_cast<uint8_t>(payload.seq & 0xFFU);
        out[frame + 1U].data[1] = static_cast<uint8_t>((payload.seq >> 8U) & 0xFFU);
        for (uint8_t axis = 0U; axis < 3U; ++axis)
        {
            const uint16_t value =
                static_cast<uint16_t>(payload.word[4U + 3U * frame + axis]);
            out[frame + 1U].data[2U + 2U * axis]      = static_cast<uint8_t>(value & 0xFFU);
            out[frame + 1U].data[2U + 2U * axis + 1U] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
        }
    }
}

} // namespace protocol
} // namespace imu_module
