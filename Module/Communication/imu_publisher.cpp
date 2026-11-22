/**
 * @file    imu_publisher.cpp
 * @brief   裸机测量发布实现：取快照 → 编码 → 裸 HAL FDCAN1 / 裸 LL USART1 TX DMA。
 */

#include "imu_publisher.h"

#include "fdcan.h"
#include "imu_config.h"
#include "imu_fusion.h"
#include "main.h"
#include "usart.h"

extern "C" {
volatile uint32_t imu_pub_frames                                            = 0U;
volatile uint32_t imu_pub_can_busy                                          = 0U;
volatile uint32_t imu_pub_can_err                                           = 0U;
volatile uint32_t imu_pub_uart_sent                                         = 0U;
volatile uint32_t imu_pub_uart_busy                                         = 0U;
volatile uint32_t imu_pub_uart_err                                          = 0U;
volatile uint32_t imu_pub_snapshot_seq                                      = 0U;
volatile uint8_t  imu_pub_uart_last[imu_module::protocol::kUartFrameSize]   = {};
volatile uint32_t imu_pub_can_base                                          = 0U;
volatile uint8_t  imu_pub_can_last[imu_module::protocol::kCanFrameCount][8] = {};
}

namespace imu_module
{
namespace publisher
{
namespace
{

uint8_t s_uart_frame[protocol::kUartFrameSize]{};
bool    s_uart_dma_busy = false;
bool    s_initialized   = false;

void uart_dma_clear_flags()
{
    DMA1->IFCR = DMA_IFCR_CTCIF4 | DMA_IFCR_CHTIF4 | DMA_IFCR_CTEIF4;
}

void publish_uart(const protocol::payload_t &payload)
{
    if (s_uart_dma_busy)
    {
        const uint32_t isr = DMA1->ISR;
        if ((isr & (DMA_ISR_TCIF4 | DMA_ISR_TEIF4)) == 0U)
        {
            ++imu_pub_uart_busy;
            return;
        }
        LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_4);
        uart_dma_clear_flags();
        s_uart_dma_busy = false;
        if ((isr & DMA_ISR_TEIF4) != 0U)
        {
            ++imu_pub_uart_err;
        }
    }

    (void)protocol::encode_uart_frame(payload, s_uart_frame);
    for (std::size_t i = 0U; i < protocol::kUartFrameSize; ++i)
    {
        imu_pub_uart_last[i] = s_uart_frame[i];
    }

    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_CHANNEL_4, reinterpret_cast<uint32_t>(s_uart_frame));
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_4, protocol::kUartFrameSize);
    s_uart_dma_busy = true;
    __DSB();
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_4);
    ++imu_pub_uart_sent;
}

void publish_can(const protocol::payload_t &payload)
{
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < protocol::kCanFrameCount)
    {
        ++imu_pub_can_busy;
        return;
    }

    protocol::can_frame_t frames[protocol::kCanFrameCount];
    protocol::encode_can_frames(config::kNodeId, payload, frames);

    FDCAN_TxHeaderTypeDef hdr{};
    hdr.IdType              = FDCAN_STANDARD_ID;
    hdr.TxFrameType         = FDCAN_DATA_FRAME;
    hdr.DataLength          = FDCAN_DLC_BYTES_8;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker       = 0U;

    for (std::size_t f = 0U; f < protocol::kCanFrameCount; ++f)
    {
        hdr.Identifier = frames[f].id;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, frames[f].data) != HAL_OK)
        {
            ++imu_pub_can_err;
            return;
        }
    }

    imu_pub_can_base = frames[0].id;
    for (std::size_t f = 0U; f < protocol::kCanFrameCount; ++f)
    {
        for (std::size_t b = 0U; b < 8U; ++b)
        {
            imu_pub_can_last[f][b] = frames[f].data[b];
        }
    }
    ++imu_pub_frames;
}

} // namespace

pyro::status_t init()
{
    if (s_initialized)
    {
        return pyro::PYRO_ALREADY_INIT;
    }

    protocol::crc16_hw_init();

    if (config::kPublishUart)
    {
        LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_4);
        for (uint32_t guard = 0U; guard < 1000U; ++guard)
        {
            if (!LL_DMA_IsEnabledChannel(DMA1, LL_DMA_CHANNEL_4))
            {
                break;
            }
        }
        uart_dma_clear_flags();
        LL_DMA_SetPeriphAddress(
            DMA1, LL_DMA_CHANNEL_4,
            LL_USART_DMA_GetRegAddr(USART1, LL_USART_DMA_REG_DATA_TRANSMIT));
        LL_USART_EnableDMAReq_TX(USART1);
        s_uart_dma_busy = false;
    }

    if (config::kPublishCan)
    {
        if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
        {
            return pyro::PYRO_ERROR;
        }
    }

    s_initialized = true;
    return pyro::PYRO_OK;
}

void publish_once()
{
    if (!s_initialized)
    {
        return;
    }

    const imu_snapshot_t    snapshot = fusion::snapshot();
    const protocol::payload_t payload = protocol::encode_payload(snapshot);
    imu_pub_snapshot_seq              = snapshot.sequence;

    if (config::kPublishUart)
    {
        publish_uart(payload);
    }

    if (config::kPublishCan)
    {
        publish_can(payload);
    }
    else
    {
        ++imu_pub_frames;
    }
}

} // namespace publisher
} // namespace imu_module
