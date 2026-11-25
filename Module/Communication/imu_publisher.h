/**
 * @file    imu_publisher.h
 * @brief   裸机测量发布接口（直接基于 HAL FDCAN + LL USART1 DMA1_Ch4）。
 */

#ifndef IMU_MODULE_COMMUNICATION_IMU_PUBLISHER_H
#define IMU_MODULE_COMMUNICATION_IMU_PUBLISHER_H

#include <cstdint>

#include "imu_protocol.h"
#include "pyro_core_def.h"

namespace imu_module
{
namespace publisher
{

/** 初始化硬件 CRC 与使能的发布/接收外设（FDCAN1 Start + 滤波 / USART1 TX+RX DMA）。 */
pyro::status_t init();

/** 主循环非阻塞发布一拍：取快照 → 编码 → 提交 USART1 DMA 与 FDCAN1 TX FIFO。 */
void publish_once();

/** 非阻塞轮询 UART/CAN 下行指令、执行命令并冲刷待发应答/请求帧。 */
void poll();

protocol::report_mode_t report_mode();
uint16_t                report_rate_hz();
uint32_t                mode_seq();

} // namespace publisher
} // namespace imu_module

extern "C" {
extern volatile uint32_t imu_pub_frames;
extern volatile uint32_t imu_pub_can_busy;
extern volatile uint32_t imu_pub_can_err;
extern volatile uint32_t imu_pub_uart_sent;
extern volatile uint32_t imu_pub_uart_busy;
extern volatile uint32_t imu_pub_uart_err;
extern volatile uint32_t imu_pub_cmd_rx;
extern volatile uint32_t imu_pub_cmd_err;
extern volatile uint32_t imu_pub_mode;
extern volatile uint32_t imu_pub_rate_hz;
extern volatile uint32_t imu_pub_direct;
extern volatile uint32_t imu_pub_snapshot_seq;
extern volatile uint8_t  imu_pub_uart_last[imu_module::protocol::kUartFrameSize];
extern volatile uint32_t imu_pub_can_base;
extern volatile uint8_t  imu_pub_can_last[imu_module::protocol::kCanFrameCount][8];
}

#endif /* IMU_MODULE_COMMUNICATION_IMU_PUBLISHER_H */
