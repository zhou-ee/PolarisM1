#ifndef __LSM6DSV16X_MIDDLEWARE_H__
#define __LSM6DSV16X_MIDDLEWARE_H__

#include "main.h"

#ifdef __cplusplus
#include <cstdint>

/* 单次 SPI 事务的最大数据字节数（不含地址字节）。
 * FIFO 批读一次最多 MAX_BURST/7 = 36 字（1 字 = 1 TAG + 6 数据）。 */
constexpr uint16_t LSM6DSV16X_MAX_BURST = 256U;
constexpr uint8_t  LSM6DSV16X_TIMEOUT_MS = 0xFF;

/* 单笔 DMA 事务的完成等待上限（ms），避免总线异常时拖死采集周期。 */
constexpr uint32_t LSM6DSV16X_CPLT_TIMEOUT_MS = 2U;

/* 小读上限；超过此长度改用大读双缓冲槽。 */
constexpr uint16_t LSM6DSV16X_SYNC_READ_MAX = 2U;

class lsm6dsv16x_t
{
public:
    lsm6dsv16x_t() = default;
    virtual ~lsm6dsv16x_t();

    virtual bool read_regs(uint8_t reg, uint8_t *buf, uint16_t len) = 0;
    virtual bool write_regs(uint8_t reg, uint8_t *buf, uint16_t len) = 0;

    virtual bool read_fifo(uint8_t *buf, uint16_t capacity, uint16_t request_len,
                           uint16_t &received_len);

    virtual bool read_regs_request(uint8_t reg, uint16_t len)
    {
        (void)reg;
        (void)len;
        return false;
    }
    virtual bool read_regs_collect(uint8_t *buf, uint16_t len)
    {
        (void)buf;
        (void)len;
        return false;
    }
    virtual bool wait_dma(uint32_t timeout_ms)
    {
        (void)timeout_ms;
        return true;
    }

    bool read_reg(const uint8_t reg, uint8_t *buf)
    {
        return read_regs(reg, buf, 1);
    }
    bool write_reg(const uint8_t reg, uint8_t val)
    {
        return write_regs(reg, &val, 1);
    }
};

/** 基于纯裸 LL（SPI1 + DMA1 Channel1/Channel2）的 LSM6DSV16X SPI 传输实现。 */
class lsm6dsv16x_spi_t : public lsm6dsv16x_t
{
public:
    lsm6dsv16x_spi_t(GPIO_TypeDef *cs_port, uint16_t cs_pin, bool dma_enable);

    bool read_regs(uint8_t reg, uint8_t *buf, uint16_t len) override;
    bool write_regs(uint8_t reg, uint8_t *buf, uint16_t len) override;
    bool read_fifo(uint8_t *buf, uint16_t capacity, uint16_t request_len,
                   uint16_t &received_len) override;
    bool read_regs_request(uint8_t reg, uint16_t len) override;
    bool read_regs_collect(uint8_t *buf, uint16_t len) override;
    bool wait_dma(uint32_t timeout_ms) override;

    void on_rx_dma_isr();
    void on_tx_dma_isr();

private:
    GPIO_TypeDef *_cs_port;
    uint16_t      _cs_pin;
    bool          _dma_enable;

    uint8_t  _slot{};
    uint16_t _prev_len{};

    uint8_t  _sm_tx[LSM6DSV16X_SYNC_READ_MAX + 1U]{};
    uint8_t  _sm_rx[LSM6DSV16X_SYNC_READ_MAX + 1U]{};
    uint16_t _sm_len{};

    bool          _in_flight{false};
    bool          _result_ready{false};
    volatile bool _dma_busy{false};
    volatile bool _dma_done{false};
    volatile uint32_t _dma_err{0U};

    uint8_t _tx[2][LSM6DSV16X_MAX_BURST + 1U]{};
    uint8_t _rx[2][LSM6DSV16X_MAX_BURST + 1U]{};

    void cs_low() const;
    void cs_high() const;

    bool ll_spi_txrx(const uint8_t *tx, uint8_t *rx, uint16_t size, uint32_t timeout_ms);
    void stop_dma();
    bool start_dma(const uint8_t *tx, uint8_t *rx, uint16_t size);
};

extern "C" {
#endif /* __cplusplus */

void lsm6dsv16x_spi1_dma_rx_isr(void);
void lsm6dsv16x_spi1_dma_tx_isr(void);

#ifdef __cplusplus
}
#endif

#endif /* __LSM6DSV16X_MIDDLEWARE_H__ */
