/**
 * @file    imu_protocol.h
 * @brief   协议 v1 编解码（纯数据打包 + STM32G4 硬件 CRC 寄存器）。
 */

#ifndef IMU_MODULE_COMMUNICATION_IMU_PROTOCOL_H
#define IMU_MODULE_COMMUNICATION_IMU_PROTOCOL_H

#include <cstddef>
#include <cstdint>

#include "imu_fusion.h"

namespace imu_module
{
namespace protocol
{

constexpr std::size_t kPayloadSize   = 20U; /* 十个 int16 测量字 */
constexpr std::size_t kUartFrameSize = 26U; /* 帧头 2 + 长度 2 + 负载 20 + CRC 2 */
constexpr uint8_t     kUartSync0     = 0xA5U;
constexpr uint8_t     kUartSync1     = 0x5AU;
constexpr std::size_t kCanFrameCount = 3U;
constexpr uint32_t    kCanBaseId     = 0x300U;
constexpr uint32_t    kCanIdStep     = 0x10U;
constexpr uint8_t     kNodeIdMax     = 31U;
constexpr float       kQuatScale     = 32767.0f;

constexpr uint16_t kModuleAccRangeG    = 4U;    /* ±g */
constexpr uint16_t kModuleGyroRangeDps = 2000U; /* ±°/s */

constexpr float kAccMps2PerLsb =
    static_cast<float>(kModuleAccRangeG) * 9.80665f / 32768.0f;
constexpr float kGyroRpsPerLsb =
    static_cast<float>(kModuleGyroRangeDps) / 32768.0f * 0.0174532925199433f;

struct payload_t
{
    int16_t word[10];
};

struct can_frame_t
{
    uint32_t id;
    uint8_t  data[8];
};

/** 初始化 STM32G4 硬件 CRC 外设（CRC-16：poly 0x1021，init 0xFFFF，输入按字节反转，输出反转）。 */
void crc16_hw_init();

/** 使用硬件 CRC 寄存器计算 CRC-16（与原 pyro_crc 查表结果逐字节一致）。 */
uint16_t crc16_hw(const uint8_t *data, std::size_t len);

/** 由融合快照生成 20 字节公共测量负载（十个 int16）。 */
payload_t encode_payload(const imu_snapshot_t &snapshot);

/** 生成完整 26 字节 UART 帧（帧尾追加小端硬件 CRC-16）。 */
std::size_t encode_uart_frame(const payload_t &payload, uint8_t out[kUartFrameSize]);

/** 生成一组三帧经典 CAN（base_id + 0/1/2）。 */
void encode_can_frames(uint8_t node_id, const payload_t &payload,
                       can_frame_t out[kCanFrameCount]);

uint32_t can_base_id(uint8_t node_id);
int32_t  round_clamp(float value, int32_t low, int32_t high);

} // namespace protocol
} // namespace imu_module

#endif /* IMU_MODULE_COMMUNICATION_IMU_PROTOCOL_H */
