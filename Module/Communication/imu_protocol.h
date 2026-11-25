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

constexpr std::size_t kPayloadSize        = 22U; /* uint16 seq + 十个 int16 测量字 */
constexpr std::size_t kUartFrameSize      = 28U; /* 帧头 2 + 长度 2 + 负载 22 + CRC 2 */
constexpr std::size_t kUartCmdPayloadSize = 8U;  /* 配置/应答统一 8 字节载荷 */
constexpr std::size_t kUartCmdFrameSize   = 14U; /* 帧头 2 + 长度 2 + 载荷 8 + CRC 2 */
constexpr uint8_t     kUartSync0          = 0xA5U;
constexpr uint8_t     kUartSync1          = 0x5AU;
constexpr std::size_t kCanFrameCount      = 3U;
constexpr uint32_t    kCanBaseId          = 0x300U;
constexpr uint32_t    kCanIdStep          = 0x10U;
constexpr uint32_t    kCanCmdRxOffset     = 0x08U;
constexpr uint32_t    kCanCmdTxOffset     = 0x09U;
constexpr uint8_t     kNodeIdMax          = 31U;
constexpr float       kQuatScale          = 32767.0f;
constexpr float       kRawScale           = 32767.0f;
constexpr int32_t     kRawClampMin        = -32767;
constexpr int32_t     kRawClampMax        = 32767;

constexpr uint8_t kCanMaskQuat = 0x01U;
constexpr uint8_t kCanMaskAcc  = 0x02U;
constexpr uint8_t kCanMaskGyro = 0x04U;
constexpr uint8_t kCanMaskAll  = 0x07U;

enum class report_mode_t : uint8_t
{
    active  = 0U,
    passive = 1U,
};

enum class cmd_id_t : uint8_t
{
    set_mode   = 0x01U, /* B1=mode(0/1), B2..B3=rate_hz(uint16 LE, 0..1000), CAN B4=active_mask(0->0x07) */
    set_direct = 0x02U, /* B1=direct(1..24) */
    req_sample = 0x03U, /* CAN: B1=req_mask(0->0x07, bit0=quat,bit1=acc,bit2=gyro); UART: 返回完整帧 */
};

enum class cmd_status_t : uint8_t
{
    ok          = 0x00U,
    param_error = 0x01U,
    unknown_cmd = 0x02U,
};

constexpr uint16_t kModuleAccRangeG    = 4U;    /* ±g */
constexpr uint16_t kModuleGyroRangeDps = 2000U; /* ±°/s */

constexpr float kAccMps2PerLsb =
    static_cast<float>(kModuleAccRangeG) * 9.80665f / kRawScale;
constexpr float kGyroRpsPerLsb =
    static_cast<float>(kModuleGyroRangeDps) / kRawScale * 0.0174532925199433f;

struct payload_t
{
    int16_t  word[10];
    uint16_t seq;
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

/** 由融合快照生成 22 字节公共测量负载（十个 int16 测量字，seq 由发送侧填充）。 */
payload_t encode_payload(const imu_snapshot_t &snapshot);

/** 生成完整 28 字节 UART 测量帧（帧尾追加小端硬件 CRC-16）。 */
std::size_t encode_uart_frame(const payload_t &payload, uint8_t out[kUartFrameSize]);

/** 生成完整 14 字节 UART 指令/应答帧（帧尾追加小端硬件 CRC-16）。 */
std::size_t encode_uart_cmd_frame(const uint8_t cmd[kUartCmdPayloadSize],
                                  uint8_t out[kUartCmdFrameSize]);

/** 生成一组三帧经典 CAN（base_id + 0/1/2）。 */
void encode_can_frames(uint8_t node_id, const payload_t &payload,
                       can_frame_t out[kCanFrameCount]);

uint32_t can_base_id(uint8_t node_id);
uint32_t can_cmd_rx_id(uint8_t node_id);
uint32_t can_cmd_tx_id(uint8_t node_id);
int32_t  round_clamp(float value, int32_t low, int32_t high);

} // namespace protocol
} // namespace imu_module

#endif /* IMU_MODULE_COMMUNICATION_IMU_PROTOCOL_H */
