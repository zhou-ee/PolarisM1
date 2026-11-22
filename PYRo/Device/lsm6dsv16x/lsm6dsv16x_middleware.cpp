#include "lsm6dsv16x_middleware.h"
#include "lsm6dsv16x_reg.h"

namespace
{
lsm6dsv16x_spi_t *volatile s_dma_owner = nullptr;

inline void dma_clear_rx_flags()
{
    DMA1->IFCR = DMA_IFCR_CTCIF1 | DMA_IFCR_CHTIF1 | DMA_IFCR_CTEIF1;
}

inline void dma_clear_tx_flags()
{
    DMA1->IFCR = DMA_IFCR_CTCIF2 | DMA_IFCR_CHTIF2 | DMA_IFCR_CTEIF2;
}
} // namespace

lsm6dsv16x_t::~lsm6dsv16x_t() = default;

bool lsm6dsv16x_t::read_fifo(uint8_t *buf, const uint16_t capacity,
                             const uint16_t request_len, uint16_t &received_len)
{
    received_len = 0U;
    if (request_len == 0U)
    {
        return true;
    }
    if (!buf || request_len > capacity || request_len > LSM6DSV16X_MAX_BURST)
    {
        return false;
    }
    if (!read_regs(LSM6DSV16X::FIFO_DATA_OUT_TAG, buf, request_len))
    {
        return false;
    }
    received_len = request_len;
    return true;
}

lsm6dsv16x_spi_t::lsm6dsv16x_spi_t(GPIO_TypeDef *cs_port, const uint16_t cs_pin,
                                   const bool dma_enable)
    : _cs_port(cs_port), _cs_pin(cs_pin), _dma_enable(dma_enable)
{
}

void lsm6dsv16x_spi_t::cs_low() const
{
    LL_GPIO_ResetOutputPin(_cs_port, _cs_pin);
}

void lsm6dsv16x_spi_t::cs_high() const
{
    LL_GPIO_SetOutputPin(_cs_port, _cs_pin);
}

bool lsm6dsv16x_spi_t::ll_spi_txrx(const uint8_t *tx, uint8_t *rx,
                                   const uint16_t size, const uint32_t timeout_ms)
{
    if (_dma_busy)
    {
        return false;
    }
    if (!LL_SPI_IsEnabled(SPI1))
    {
        LL_SPI_Enable(SPI1);
    }
    while (LL_SPI_IsActiveFlag_RXNE(SPI1))
    {
        (void)LL_SPI_ReceiveData8(SPI1);
    }
    LL_SPI_ClearFlag_OVR(SPI1);

    const uint32_t start_ms = HAL_GetTick();
    for (uint16_t i = 0U; i < size; ++i)
    {
        while (!LL_SPI_IsActiveFlag_TXE(SPI1))
        {
            if ((HAL_GetTick() - start_ms) >= timeout_ms)
            {
                return false;
            }
        }
        LL_SPI_TransmitData8(SPI1, tx[i]);
        while (!LL_SPI_IsActiveFlag_RXNE(SPI1))
        {
            if ((HAL_GetTick() - start_ms) >= timeout_ms)
            {
                return false;
            }
        }
        const uint8_t byte = LL_SPI_ReceiveData8(SPI1);
        if (rx != nullptr)
        {
            rx[i] = byte;
        }
    }
    while (LL_SPI_IsActiveFlag_BSY(SPI1))
    {
        if ((HAL_GetTick() - start_ms) >= timeout_ms)
        {
            return false;
        }
    }
    return true;
}

void lsm6dsv16x_spi_t::stop_dma()
{
    LL_SPI_DisableDMAReq_TX(SPI1);
    LL_SPI_DisableDMAReq_RX(SPI1);
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_2);
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_1);
    for (uint32_t guard = 0U; guard < 1000U; ++guard)
    {
        if (!LL_DMA_IsEnabledChannel(DMA1, LL_DMA_CHANNEL_2) &&
            !LL_DMA_IsEnabledChannel(DMA1, LL_DMA_CHANNEL_1))
        {
            break;
        }
    }
    /* ST 勘误 2.3.1：必须在通道关闭后再清具体的 TCIF/HTIF/TEIF 标志。 */
    dma_clear_rx_flags();
    dma_clear_tx_flags();
}

bool lsm6dsv16x_spi_t::start_dma(const uint8_t *tx, uint8_t *rx, const uint16_t size)
{
    if (_dma_busy || _in_flight)
    {
        return false;
    }

    if (!LL_SPI_IsEnabled(SPI1))
    {
        LL_SPI_Enable(SPI1);
    }
    stop_dma();
    while (LL_SPI_IsActiveFlag_RXNE(SPI1))
    {
        (void)LL_SPI_ReceiveData8(SPI1);
    }
    LL_SPI_ClearFlag_OVR(SPI1);

    const uint32_t spi_dr = LL_SPI_DMA_GetRegAddr(SPI1);
    LL_DMA_SetPeriphAddress(DMA1, LL_DMA_CHANNEL_1, spi_dr);
    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_CHANNEL_1, reinterpret_cast<uint32_t>(rx));
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_1, size);
    LL_DMA_EnableIT_TC(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_EnableIT_TE(DMA1, LL_DMA_CHANNEL_1);

    LL_DMA_SetPeriphAddress(DMA1, LL_DMA_CHANNEL_2, spi_dr);
    LL_DMA_SetMemoryAddress(DMA1, LL_DMA_CHANNEL_2, reinterpret_cast<uint32_t>(tx));
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_2, size);
    LL_DMA_EnableIT_TE(DMA1, LL_DMA_CHANNEL_2);

    _in_flight  = true;
    _dma_done   = false;
    _dma_err    = 0U;
    _dma_busy   = true;
    s_dma_owner = this;

    cs_low();
    __DSB();
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_2);
    LL_SPI_EnableDMAReq_RX(SPI1);
    LL_SPI_EnableDMAReq_TX(SPI1);
    return true;
}

bool lsm6dsv16x_spi_t::read_regs_request(const uint8_t reg, const uint16_t len)
{
    if (!_dma_enable || len == 0U || len > LSM6DSV16X_SYNC_READ_MAX ||
        _sm_len != 0U || _prev_len != 0U)
    {
        return false;
    }

    _sm_tx[0] = static_cast<uint8_t>(reg | LSM6DSV16X::SPI_READ_BIT);
    for (uint16_t i = 1U; i <= len; ++i)
    {
        _sm_tx[i] = 0x00U;
    }

    if (!start_dma(_sm_tx, _sm_rx, static_cast<uint16_t>(len + 1U)))
    {
        return false;
    }
    _sm_len = len;
    return true;
}

bool lsm6dsv16x_spi_t::read_regs_collect(uint8_t *buf, const uint16_t len)
{
    if (len == 0U || len > LSM6DSV16X_SYNC_READ_MAX || _sm_len != len || !buf || !_result_ready)
    {
        return false;
    }
    for (uint16_t i = 0U; i < len; ++i)
    {
        buf[i] = _sm_rx[i + 1U];
    }
    _sm_len       = 0U;
    _result_ready = false;
    return true;
}

bool lsm6dsv16x_spi_t::wait_dma(const uint32_t timeout_ms)
{
    if (!_dma_enable)
    {
        return true;
    }
    if (!_in_flight)
    {
        return _result_ready;
    }

    const uint32_t start_ms = HAL_GetTick();
    while (!_dma_done)
    {
        if ((HAL_GetTick() - start_ms) >= timeout_ms)
        {
            _dma_busy = false;
            stop_dma();
            while (LL_SPI_IsActiveFlag_RXNE(SPI1))
            {
                (void)LL_SPI_ReceiveData8(SPI1);
            }
            LL_SPI_ClearFlag_OVR(SPI1);
            cs_high();
            _dma_done     = false;
            _in_flight    = false;
            _result_ready = false;
            _sm_len       = 0U;
            _prev_len     = 0U;
            return false;
        }
    }

    __DSB();
    _dma_done  = false;
    _dma_busy  = false;
    _in_flight = false;
    if (_dma_err != 0U)
    {
        _result_ready = false;
        _sm_len       = 0U;
        _prev_len     = 0U;
        return false;
    }
    _result_ready = true;
    return true;
}

bool lsm6dsv16x_spi_t::read_regs(const uint8_t reg, uint8_t *buf, const uint16_t len)
{
    if (!buf || len == 0U || len > LSM6DSV16X_MAX_BURST || _sm_len != 0U || _prev_len != 0U)
    {
        return false;
    }

    uint8_t *tx = (len <= LSM6DSV16X_SYNC_READ_MAX) ? _sm_tx : _tx[_slot];
    uint8_t *rx = (len <= LSM6DSV16X_SYNC_READ_MAX) ? _sm_rx : _rx[_slot];
    tx[0] = static_cast<uint8_t>(reg | LSM6DSV16X::SPI_READ_BIT);
    for (uint16_t i = 1U; i <= len; ++i)
    {
        tx[i] = 0x00U;
    }

    cs_low();
    const bool ok = ll_spi_txrx(tx, rx, static_cast<uint16_t>(len + 1U), LSM6DSV16X_TIMEOUT_MS);
    cs_high();
    if (!ok)
    {
        return false;
    }
    for (uint16_t i = 0U; i < len; ++i)
    {
        buf[i] = rx[i + 1U];
    }
    return true;
}

bool lsm6dsv16x_spi_t::read_fifo(uint8_t *buf, const uint16_t capacity,
                                 const uint16_t request_len, uint16_t &received_len)
{
    received_len = 0U;
    if (!_dma_enable)
    {
        return lsm6dsv16x_t::read_fifo(buf, capacity, request_len, received_len);
    }
    if (_sm_len != 0U || request_len > LSM6DSV16X_MAX_BURST || request_len > capacity ||
        _prev_len > capacity || ((request_len > 0U || _prev_len > 0U) && !buf))
    {
        return false;
    }

    if (_prev_len > 0U)
    {
        if (!_result_ready)
        {
            return false;
        }
        const uint8_t *prev = _rx[_slot ^ 1U];
        for (uint16_t i = 0U; i < _prev_len; ++i)
        {
            buf[i] = prev[i + 1U];
        }
        received_len  = _prev_len;
        _prev_len     = 0U;
        _result_ready = false;
    }
    if (request_len == 0U)
    {
        return true;
    }

    uint8_t *tx = _tx[_slot];
    uint8_t *rx = _rx[_slot];
    tx[0] = static_cast<uint8_t>(LSM6DSV16X::FIFO_DATA_OUT_TAG | LSM6DSV16X::SPI_READ_BIT);
    for (uint16_t i = 1U; i <= request_len; ++i)
    {
        tx[i] = 0x00U;
    }
    if (!start_dma(tx, rx, static_cast<uint16_t>(request_len + 1U)))
    {
        return false;
    }
    _slot    ^= 1U;
    _prev_len = request_len;
    return true;
}

bool lsm6dsv16x_spi_t::write_regs(const uint8_t reg, uint8_t *buf, const uint16_t len)
{
    if (!buf || len == 0U || len > LSM6DSV16X_SYNC_READ_MAX || _sm_len != 0U || _prev_len != 0U)
    {
        return false;
    }

    _sm_tx[0] = static_cast<uint8_t>(reg & LSM6DSV16X::SPI_WRITE_MASK);
    for (uint16_t i = 0U; i < len; ++i)
    {
        _sm_tx[i + 1U] = buf[i];
    }

    cs_low();
    const bool ok = ll_spi_txrx(_sm_tx, nullptr, static_cast<uint16_t>(len + 1U),
                                LSM6DSV16X_TIMEOUT_MS);
    cs_high();
    return ok;
}

void lsm6dsv16x_spi_t::on_rx_dma_isr()
{
    const uint32_t isr = DMA1->ISR;
    if ((isr & (DMA_ISR_TCIF1 | DMA_ISR_TEIF1)) == 0U)
    {
        dma_clear_rx_flags();
        return;
    }

    LL_SPI_DisableDMAReq_TX(SPI1);
    LL_SPI_DisableDMAReq_RX(SPI1);
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_2);
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_1);
    dma_clear_rx_flags();

    if ((isr & DMA_ISR_TEIF1) != 0U)
    {
        _dma_err |= 0x01U;
    }
    else
    {
        for (uint32_t guard = 0U; guard < 2000U; ++guard)
        {
            if (!LL_SPI_IsActiveFlag_BSY(SPI1))
            {
                break;
            }
        }
        if (LL_SPI_IsActiveFlag_BSY(SPI1))
        {
            _dma_err |= 0x04U;
        }
        if (LL_SPI_IsActiveFlag_OVR(SPI1))
        {
            LL_SPI_ClearFlag_OVR(SPI1);
            _dma_err |= 0x02U;
        }
    }

    if (_dma_busy)
    {
        _dma_busy = false;
        cs_high();
        _dma_done = true;
    }
}

void lsm6dsv16x_spi_t::on_tx_dma_isr()
{
    const uint32_t isr = DMA1->ISR;
    if ((isr & DMA_ISR_TEIF2) == 0U)
    {
        dma_clear_tx_flags();
        return;
    }

    LL_SPI_DisableDMAReq_TX(SPI1);
    LL_SPI_DisableDMAReq_RX(SPI1);
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_2);
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_1);
    dma_clear_tx_flags();

    _dma_err |= 0x01U;
    if (_dma_busy)
    {
        _dma_busy = false;
        cs_high();
        _dma_done = true;
    }
}

extern "C" void lsm6dsv16x_spi1_dma_rx_isr(void)
{
    lsm6dsv16x_spi_t *owner = s_dma_owner;
    if (owner != nullptr)
    {
        owner->on_rx_dma_isr();
    }
}

extern "C" void lsm6dsv16x_spi1_dma_tx_isr(void)
{
    lsm6dsv16x_spi_t *owner = s_dma_owner;
    if (owner != nullptr)
    {
        owner->on_tx_dma_isr();
    }
}
