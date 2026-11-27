/**
 * @file    imu_publisher.cpp
 * @brief   裸机测量发布与配置指令接收（HAL FDCAN1 + LL USART1 TX/RX DMA + 硬件 CRC）。
 */

#include "imu_publisher.h"

#include <cstring>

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
volatile uint32_t imu_pub_cmd_rx                                            = 0U;
volatile uint32_t imu_pub_cmd_err                                           = 0U;
volatile uint32_t imu_pub_uart_cmd_rx                                       = 0U;
volatile uint32_t imu_pub_can_cmd_rx                                        = 0U;
volatile uint32_t imu_pub_req_samples                                       = 0U;
volatile uint32_t imu_pub_uart_rx_bytes                                     = 0U;
volatile uint32_t imu_pub_uart_rx_err                                       = 0U;
volatile uint32_t imu_pub_mode                                              = 0U;
volatile uint32_t imu_pub_rate_hz                                           = imu_module::config::kDefaultReportRateHz;
volatile uint32_t imu_pub_can_active_mask                                   = imu_module::protocol::kCanMaskAll;
volatile uint32_t imu_pub_direct                                            = static_cast<uint32_t>(k_imu_direct);
volatile uint32_t imu_pub_uart_seq                                          = 0U;
volatile uint32_t imu_pub_can_seq                                           = 0U;
volatile uint32_t imu_pub_last_cmd_bus                                      = 0U;
volatile uint32_t imu_pub_last_cmd_status                                   = 0U;
volatile uint8_t  imu_pub_last_cmd[imu_module::protocol::kUartCmdPayloadSize]  = {};
volatile uint8_t  imu_pub_last_resp[imu_module::protocol::kUartCmdPayloadSize] = {};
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

constexpr std::size_t kUartRxBufSize = 64U;

enum class cmd_bus_t : uint8_t
{
    uart = 0U,
    can  = 1U,
};

uint8_t                 s_uart_frame[protocol::kUartFrameSize]{};
uint8_t                 s_uart_resp_frame[protocol::kUartCmdFrameSize]{};
bool                    s_uart_dma_busy       = false;
bool                    s_uart_pending_resp   = false;
bool                    s_uart_pending_sample = false;

uint8_t                 s_uart_rx_buf[kUartRxBufSize]{};
std::size_t             s_uart_rx_tail = 0U;
uint8_t                 s_rx_acc[protocol::kUartCmdFrameSize]{};
std::size_t             s_rx_len = 0U;

uint8_t                 s_can_resp_buf[protocol::kUartCmdPayloadSize]{};
bool                    s_can_pending_resp = false;
uint8_t                 s_can_pending_mask = 0U;

protocol::report_mode_t s_report_mode     = protocol::report_mode_t::active;
uint16_t                s_report_rate_hz  = config::kDefaultReportRateHz;
uint8_t                 s_can_active_mask = protocol::kCanMaskAll;
uint32_t                s_mode_seq        = 0U;
uint16_t                s_uart_tx_seq    = 0U;
uint16_t                s_can_tx_seq     = 0U;
bool                    s_initialized    = false;

void uart_dma_clear_tx_flags()
{
    DMA1->IFCR = DMA_IFCR_CTCIF4 | DMA_IFCR_CHTIF4 | DMA_IFCR_CTEIF4;
}

bool poll_uart_tx_ready()
{
    if (!s_uart_dma_busy)
    {
        return true;
    }
    const uint32_t isr = DMA1->ISR;
    if ((isr & (DMA_ISR_TCIF4 | DMA_ISR_TEIF4)) == 0U)
    {
        return false;
    }
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_4);
    uart_dma_clear_tx_flags();
    s_uart_dma_busy = false;
    if ((isr & DMA_ISR_TEIF4) != 0U)
    {
        ++imu_pub_uart_err;
    }
    return true;
}

void start_uart_dma(const uint8_t *buf, std::size_t len)
{
    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_CHANNEL_4, reinterpret_cast<uint32_t>(buf));
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_4, len);
    s_uart_dma_busy = true;
    __DSB();
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_4);
    ++imu_pub_uart_sent;
}

bool send_uart_measure_now(const protocol::payload_t &payload)
{
    if (!poll_uart_tx_ready())
    {
        return false;
    }
    protocol::payload_t pkt = payload;
    pkt.seq                 = s_uart_tx_seq++;
    imu_pub_uart_seq        = s_uart_tx_seq;
    (void)protocol::encode_uart_frame(pkt, s_uart_frame);
    for (std::size_t i = 0U; i < protocol::kUartFrameSize; ++i)
    {
        imu_pub_uart_last[i] = s_uart_frame[i];
    }
    start_uart_dma(s_uart_frame, protocol::kUartFrameSize);
    return true;
}

bool send_uart_resp_now(const uint8_t resp[protocol::kUartCmdPayloadSize])
{
    (void)protocol::encode_uart_cmd_frame(resp, s_uart_resp_frame);
    if (!poll_uart_tx_ready())
    {
        s_uart_pending_resp = true;
        return false;
    }
    s_uart_pending_resp = false;
    start_uart_dma(s_uart_resp_frame, protocol::kUartCmdFrameSize);
    return true;
}

FDCAN_TxHeaderTypeDef make_can_tx_header(uint32_t id)
{
    FDCAN_TxHeaderTypeDef hdr{};
    hdr.Identifier          = id;
    hdr.IdType              = FDCAN_STANDARD_ID;
    hdr.TxFrameType         = FDCAN_DATA_FRAME;
    hdr.DataLength          = FDCAN_DLC_BYTES_8;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker       = 0U;
    return hdr;
}

bool send_can_measure_now(const protocol::payload_t &payload, uint8_t mask)
{
    const uint32_t needed =
        ((mask & protocol::kCanMaskQuat) != 0U ? 1U : 0U) +
        ((mask & protocol::kCanMaskAcc) != 0U ? 1U : 0U) +
        ((mask & protocol::kCanMaskGyro) != 0U ? 1U : 0U);
    if (needed == 0U)
    {
        return true;
    }
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < needed)
    {
        return false;
    }

    protocol::payload_t pkt = payload;
    pkt.seq                 = s_can_tx_seq;
    protocol::can_frame_t frames[protocol::kCanFrameCount];
    protocol::encode_can_frames(config::kNodeId, pkt, frames);

    FDCAN_TxHeaderTypeDef hdr = make_can_tx_header(frames[0].id);
    for (std::size_t f = 0U; f < protocol::kCanFrameCount; ++f)
    {
        if ((mask & (1U << f)) == 0U)
        {
            continue;
        }
        hdr.Identifier = frames[f].id;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, frames[f].data) != HAL_OK)
        {
            ++imu_pub_can_err;
            return true;
        }
        for (std::size_t b = 0U; b < 8U; ++b)
        {
            imu_pub_can_last[f][b] = frames[f].data[b];
        }
    }

    if ((mask & (protocol::kCanMaskAcc | protocol::kCanMaskGyro)) != 0U)
    {
        ++s_can_tx_seq;
        imu_pub_can_seq = s_can_tx_seq;
    }
    imu_pub_can_base = frames[0].id;
    ++imu_pub_frames;
    return true;
}

bool send_can_resp_now(const uint8_t resp[protocol::kUartCmdPayloadSize])
{
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < 1U)
    {
        std::memcpy(s_can_resp_buf, resp, protocol::kUartCmdPayloadSize);
        s_can_pending_resp = true;
        return false;
    }
    FDCAN_TxHeaderTypeDef hdr = make_can_tx_header(protocol::can_cmd_tx_id(config::kNodeId));
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, const_cast<uint8_t *>(resp)) != HAL_OK)
    {
        ++imu_pub_can_err;
    }
    s_can_pending_resp = false;
    return true;
}

void dispatch_resp(cmd_bus_t bus, const uint8_t resp[protocol::kUartCmdPayloadSize])
{
    imu_pub_last_cmd_status = resp[1];
    for (std::size_t i = 0U; i < protocol::kUartCmdPayloadSize; ++i)
    {
        imu_pub_last_resp[i] = resp[i];
    }
    if (bus == cmd_bus_t::uart)
    {
        if (config::kPublishUart)
        {
            (void)send_uart_resp_now(resp);
        }
    }
    else
    {
        if (config::kPublishCan)
        {
            (void)send_can_resp_now(resp);
        }
    }
}

void handle_command(cmd_bus_t bus, const uint8_t cmd[protocol::kUartCmdPayloadSize])
{
    ++imu_pub_cmd_rx;
    if (bus == cmd_bus_t::uart)
    {
        ++imu_pub_uart_cmd_rx;
    }
    else
    {
        ++imu_pub_can_cmd_rx;
    }
    imu_pub_last_cmd_bus = static_cast<uint32_t>(bus);
    for (std::size_t i = 0U; i < protocol::kUartCmdPayloadSize; ++i)
    {
        imu_pub_last_cmd[i] = cmd[i];
    }

    const uint8_t raw_cmd = cmd[0];
    uint8_t       resp[protocol::kUartCmdPayloadSize]{};
    resp[0] = static_cast<uint8_t>(raw_cmd | 0x80U);

    switch (static_cast<protocol::cmd_id_t>(raw_cmd))
    {
    case protocol::cmd_id_t::set_mode:
    {
        const uint8_t  mode_val = cmd[1];
        const uint16_t rate_val =
            static_cast<uint16_t>(cmd[2]) | (static_cast<uint16_t>(cmd[3]) << 8U);
        const uint8_t req_mask = (cmd[4] == 0U) ? protocol::kCanMaskAll : cmd[4];
        const bool mode_valid = (mode_val <= static_cast<uint8_t>(protocol::report_mode_t::passive));
        const bool rate_valid = (mode_val == static_cast<uint8_t>(protocol::report_mode_t::passive)) ||
                                (rate_val <= config::kMaxReportRateHz);
        const bool mask_valid = (bus == cmd_bus_t::uart) ||
                                (mode_val == static_cast<uint8_t>(protocol::report_mode_t::passive)) ||
                                ((req_mask & static_cast<uint8_t>(~protocol::kCanMaskAll)) == 0U);

        if (mode_valid && rate_valid && mask_valid)
        {
            s_report_mode = static_cast<protocol::report_mode_t>(mode_val);
            s_report_rate_hz =
                (s_report_mode == protocol::report_mode_t::active) ? rate_val : 0U;
            if (bus == cmd_bus_t::can &&
                s_report_mode == protocol::report_mode_t::active)
            {
                s_can_active_mask = req_mask;
            }
            ++s_mode_seq;
            imu_pub_mode            = static_cast<uint32_t>(s_report_mode);
            imu_pub_rate_hz         = s_report_rate_hz;
            imu_pub_can_active_mask = s_can_active_mask;
            resp[1]                 = static_cast<uint8_t>(protocol::cmd_status_t::ok);
        }
        else
        {
            ++imu_pub_cmd_err;
            resp[1] = static_cast<uint8_t>(protocol::cmd_status_t::param_error);
        }

        const uint16_t ack_rate =
            (s_report_mode == protocol::report_mode_t::active) ? s_report_rate_hz : 0U;
        resp[2] = static_cast<uint8_t>(s_report_mode);
        resp[4] = static_cast<uint8_t>(ack_rate & 0xFFU);
        resp[5] = static_cast<uint8_t>((ack_rate >> 8U) & 0xFFU);
        if (bus == cmd_bus_t::can)
        {
            resp[6] = (s_report_mode == protocol::report_mode_t::active) ? s_can_active_mask : 0U;
        }
        dispatch_resp(bus, resp);
        break;
    }

    case protocol::cmd_id_t::set_direct:
    {
        const bool ok = fusion::set_direct(static_cast<imu_direct_t>(cmd[1]));
        if (!ok)
        {
            ++imu_pub_cmd_err;
        }
        imu_pub_direct = static_cast<uint32_t>(fusion::direct());
        resp[1]        = static_cast<uint8_t>(ok ? protocol::cmd_status_t::ok
                                                 : protocol::cmd_status_t::param_error);
        resp[2]        = static_cast<uint8_t>(fusion::direct());
        dispatch_resp(bus, resp);
        break;
    }

    case protocol::cmd_id_t::req_sample:
    {
        ++imu_pub_req_samples;
        if (bus == cmd_bus_t::uart)
        {
            imu_pub_last_cmd_status = 0U;
            if (config::kPublishUart)
            {
                const imu_snapshot_t    snapshot = fusion::snapshot();
                const protocol::payload_t payload = protocol::encode_payload(snapshot);
                imu_pub_snapshot_seq              = snapshot.sequence;
                if (!s_uart_pending_resp && send_uart_measure_now(payload))
                {
                    s_uart_pending_sample = false;
                }
                else
                {
                    s_uart_pending_sample = true;
                }
            }
        }
        else
        {
            const uint8_t mask = (cmd[1] == 0U) ? protocol::kCanMaskAll : cmd[1];
            if ((mask & static_cast<uint8_t>(~protocol::kCanMaskAll)) != 0U)
            {
                ++imu_pub_cmd_err;
                resp[1] = static_cast<uint8_t>(protocol::cmd_status_t::param_error);
                resp[2] = cmd[1];
                dispatch_resp(bus, resp);
            }
            else if (config::kPublishCan)
            {
                imu_pub_last_cmd_status = 0U;
                const imu_snapshot_t    snapshot = fusion::snapshot();
                const protocol::payload_t payload = protocol::encode_payload(snapshot);
                imu_pub_snapshot_seq              = snapshot.sequence;
                if (!send_can_measure_now(payload, mask))
                {
                    s_can_pending_mask |= mask;
                }
            }
        }
        break;
    }

    default:
        ++imu_pub_cmd_err;
        resp[1] = static_cast<uint8_t>(protocol::cmd_status_t::unknown_cmd);
        dispatch_resp(bus, resp);
        break;
    }
}

void resync_rx_acc()
{
    for (std::size_t i = 1U; i < s_rx_len; ++i)
    {
        if (s_rx_acc[i] != protocol::kUartSync0)
        {
            continue;
        }
        const std::size_t rem = s_rx_len - i;
        if (rem >= 2U && s_rx_acc[i + 1U] != protocol::kUartSync1)
        {
            continue;
        }
        std::memmove(s_rx_acc, &s_rx_acc[i], rem);
        s_rx_len = rem;
        return;
    }
    s_rx_len = 0U;
}

void feed_uart_rx_byte(uint8_t byte)
{
    if (s_rx_len == 0U)
    {
        if (byte == protocol::kUartSync0)
        {
            s_rx_acc[0] = byte;
            s_rx_len    = 1U;
        }
        return;
    }
    if (s_rx_len == 1U)
    {
        if (byte == protocol::kUartSync1)
        {
            s_rx_acc[1] = byte;
            s_rx_len    = 2U;
        }
        else if (byte != protocol::kUartSync0)
        {
            s_rx_len = 0U;
        }
        return;
    }

    s_rx_acc[s_rx_len++] = byte;

    if (s_rx_len == 4U)
    {
        const uint16_t plen =
            static_cast<uint16_t>(s_rx_acc[2]) | (static_cast<uint16_t>(s_rx_acc[3]) << 8U);
        if (plen != protocol::kUartCmdPayloadSize)
        {
            resync_rx_acc();
        }
        return;
    }

    if (s_rx_len == protocol::kUartCmdFrameSize)
    {
        const uint16_t rx_crc =
            static_cast<uint16_t>(s_rx_acc[12]) | (static_cast<uint16_t>(s_rx_acc[13]) << 8U);
        if (protocol::crc16_hw(s_rx_acc, protocol::kUartCmdFrameSize - 2U) == rx_crc)
        {
            uint8_t cmd[protocol::kUartCmdPayloadSize];
            std::memcpy(cmd, &s_rx_acc[4], protocol::kUartCmdPayloadSize);
            s_rx_len = 0U;
            handle_command(cmd_bus_t::uart, cmd);
        }
        else
        {
            ++imu_pub_cmd_err;
            resync_rx_acc();
        }
    }
}

void poll_uart_rx()
{
    const uint32_t err_flags = USART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);
    if (err_flags != 0U)
    {
        ++imu_pub_uart_rx_err;
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }

    const std::size_t wr_idx =
        (kUartRxBufSize - LL_DMA_GetDataLength(DMA1, LL_DMA_CHANNEL_3)) & (kUartRxBufSize - 1U);
    while (s_uart_rx_tail != wr_idx)
    {
        const uint8_t b = s_uart_rx_buf[s_uart_rx_tail];
        s_uart_rx_tail  = (s_uart_rx_tail + 1U) & (kUartRxBufSize - 1U);
        ++imu_pub_uart_rx_bytes;
        feed_uart_rx_byte(b);
    }
}

void poll_can_rx()
{
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
    {
        FDCAN_RxHeaderTypeDef rx_hdr{};
        uint8_t               rx_data[8]{};
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK)
        {
            break;
        }
        if (rx_hdr.IdType == FDCAN_STANDARD_ID &&
            rx_hdr.RxFrameType == FDCAN_DATA_FRAME &&
            rx_hdr.Identifier == protocol::can_cmd_rx_id(config::kNodeId) &&
            rx_hdr.DataLength == FDCAN_DLC_BYTES_8)
        {
            handle_command(cmd_bus_t::can, rx_data);
        }
    }
}

void flush_pending_tx()
{
    if (config::kPublishUart)
    {
        if (s_uart_pending_resp && poll_uart_tx_ready())
        {
            s_uart_pending_resp = false;
            start_uart_dma(s_uart_resp_frame, protocol::kUartCmdFrameSize);
        }
        else if (s_uart_pending_sample && poll_uart_tx_ready())
        {
            const imu_snapshot_t    snapshot = fusion::snapshot();
            const protocol::payload_t payload = protocol::encode_payload(snapshot);
            imu_pub_snapshot_seq              = snapshot.sequence;
            if (send_uart_measure_now(payload))
            {
                s_uart_pending_sample = false;
            }
        }
    }

    if (config::kPublishCan)
    {
        if (s_can_pending_resp && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) >= 1U)
        {
            FDCAN_TxHeaderTypeDef hdr = make_can_tx_header(protocol::can_cmd_tx_id(config::kNodeId));
            if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, s_can_resp_buf) != HAL_OK)
            {
                ++imu_pub_can_err;
            }
            s_can_pending_resp = false;
        }
        if (s_can_pending_mask != 0U)
        {
            const imu_snapshot_t    snapshot = fusion::snapshot();
            const protocol::payload_t payload = protocol::encode_payload(snapshot);
            imu_pub_snapshot_seq              = snapshot.sequence;
            if (send_can_measure_now(payload, s_can_pending_mask))
            {
                s_can_pending_mask = 0U;
            }
        }
    }
}

} // namespace

pyro::status_t init()
{
    if (s_initialized)
    {
        return pyro::PYRO_ALREADY_INIT;
    }

    protocol::crc16_hw_init();

    s_report_mode     = protocol::report_mode_t::active;
    s_report_rate_hz  = config::kDefaultReportRateHz;
    s_can_active_mask = protocol::kCanMaskAll;
    s_mode_seq        = 0U;
    s_uart_tx_seq    = 0U;
    s_can_tx_seq     = 0U;
    imu_pub_mode            = static_cast<uint32_t>(s_report_mode);
    imu_pub_rate_hz         = s_report_rate_hz;
    imu_pub_can_active_mask = s_can_active_mask;
    imu_pub_direct          = static_cast<uint32_t>(fusion::direct());
    imu_pub_uart_seq        = s_uart_tx_seq;
    imu_pub_can_seq         = s_can_tx_seq;

    if (config::kPublishUart)
    {
        LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_4);
        LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_3);
        for (uint32_t guard = 0U; guard < 1000U; ++guard)
        {
            if (!LL_DMA_IsEnabledChannel(DMA1, LL_DMA_CHANNEL_4) &&
                !LL_DMA_IsEnabledChannel(DMA1, LL_DMA_CHANNEL_3))
            {
                break;
            }
        }
        uart_dma_clear_tx_flags();
        DMA1->IFCR = DMA_IFCR_CTCIF3 | DMA_IFCR_CHTIF3 | DMA_IFCR_CTEIF3 | DMA_IFCR_CGIF3;

        LL_DMA_SetPeriphAddress(
            DMA1, LL_DMA_CHANNEL_4,
            LL_USART_DMA_GetRegAddr(USART1, LL_USART_DMA_REG_DATA_TRANSMIT));
        LL_USART_EnableDMAReq_TX(USART1);

        LL_DMA_SetMode(DMA1, LL_DMA_CHANNEL_3, LL_DMA_MODE_CIRCULAR);
        LL_DMA_SetPeriphAddress(
            DMA1, LL_DMA_CHANNEL_3,
            LL_USART_DMA_GetRegAddr(USART1, LL_USART_DMA_REG_DATA_RECEIVE));
        LL_DMA_SetMemoryAddress(DMA1, LL_DMA_CHANNEL_3, reinterpret_cast<uint32_t>(s_uart_rx_buf));
        LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_3, kUartRxBufSize);
        s_uart_rx_tail = 0U;
        s_rx_len       = 0U;
        LL_USART_EnableDMAReq_RX(USART1);
        LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_3);

        s_uart_dma_busy       = false;
        s_uart_pending_resp   = false;
        s_uart_pending_sample = false;
    }

    if (config::kPublishCan)
    {
        FDCAN_FilterTypeDef filter{};
        filter.IdType       = FDCAN_STANDARD_ID;
        filter.FilterIndex  = 0U;
        filter.FilterType   = FDCAN_FILTER_DUAL;
        filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        filter.FilterID1    = protocol::can_cmd_rx_id(config::kNodeId);
        filter.FilterID2    = protocol::can_cmd_rx_id(config::kNodeId);
        if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
        {
            return pyro::PYRO_ERROR;
        }
        if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                         FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        {
            return pyro::PYRO_ERROR;
        }
        if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
        {
            return pyro::PYRO_ERROR;
        }
        s_can_pending_resp = false;
        s_can_pending_mask = 0U;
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

    if (config::kPublishUart && !s_uart_pending_resp)
    {
        if (!send_uart_measure_now(payload))
        {
            ++imu_pub_uart_busy;
        }
    }

    if (config::kPublishCan)
    {
        if (!send_can_measure_now(payload, s_can_active_mask))
        {
            ++imu_pub_can_busy;
        }
    }
    else
    {
        ++imu_pub_frames;
    }
}

void poll()
{
    if (!s_initialized)
    {
        return;
    }

    if (config::kPublishUart)
    {
        poll_uart_rx();
    }
    if (config::kPublishCan)
    {
        poll_can_rx();
    }
    flush_pending_tx();
}

protocol::report_mode_t report_mode()
{
    return s_report_mode;
}

uint16_t report_rate_hz()
{
    return s_report_rate_hz;
}

uint32_t mode_seq()
{
    return s_mode_seq;
}

} // namespace publisher
} // namespace imu_module
