/**
 * @file    imu_module.cpp
 * @brief   产品装配入口：基于 TIM6 1 ms 中断与标志位优先级的主循环合作式调度（方案 A）。
 *
 *   TIM6_DAC_IRQHandler (1 ms ISR) ──▶ 置位 s_cap_due
 *
 *   main() while(1) → imu_module_poll():
 *     ① s_cap_due（最高优先级）──▶ capture_once() ──▶ DMA 采出样本（或陈旧超期）置位 s_algo_due
 *     ② s_algo_due              ──▶ 先清零再 fuse_once() ──▶ 产出新快照时置位 s_pub_due
 *     ③ s_pub_due               ──▶ publisher::publish_once()（非阻塞提交 CAN / UART DMA）
 */

#include "imu_module.h"

#include "imu_capture.h"
#include "imu_config.h"
#include "imu_fusion.h"
#include "imu_publisher.h"
#include "main.h"
#include "pyro_core_def.h"

volatile int32_t  imu_module_init_result   = 1;
volatile uint32_t imu_module_tick_count    = 0U;
volatile uint32_t imu_module_tick_overrun  = 0U;
volatile uint32_t imu_module_poll_count    = 0U;
volatile uint32_t imu_module_pub_due_count = 0U;

namespace imu_module
{
namespace
{

volatile bool s_ins_started    = false;
volatile bool s_cap_due        = false;
volatile bool s_algo_due       = false;
bool          s_pub_due        = false;
uint32_t      s_tick_div       = 0U;
uint32_t      s_last_algo_tick = 0U;
uint32_t      s_last_mode_seq  = 0U;
uint16_t      s_rate_accum     = 0U;

int start_ins()
{
    const pyro::status_t ins = capture::init();
    if (ins != pyro::PYRO_OK && ins != pyro::PYRO_ALREADY_INIT)
    {
        return ins == pyro::PYRO_NO_MEMORY ? -2 : (ins == pyro::PYRO_PARAM_ERROR ? -3 : -1);
    }
    const pyro::status_t fus = fusion::init();
    if (fus != pyro::PYRO_OK)
    {
        return fus == pyro::PYRO_PARAM_ERROR ? -3 : -1;
    }

    s_tick_div       = 0U;
    s_cap_due        = true; /* 上电立即可采第一拍 */
    s_algo_due       = false;
    s_pub_due        = false;
    s_last_algo_tick = HAL_GetTick();
    s_ins_started    = true;
    return 0;
}

} // namespace
} // namespace imu_module

extern "C" int imu_module_init(void)
{
    using namespace imu_module;

    if (imu_module_init_result == 0)
    {
        return 0;
    }

    if (!s_ins_started)
    {
        const int ret = start_ins();
        if (ret != 0)
        {
            imu_module_init_result = ret;
            return ret;
        }
    }

    const pyro::status_t pub = publisher::init();
    if (pub != pyro::PYRO_OK && pub != pyro::PYRO_ALREADY_INIT)
    {
        imu_module_init_result = -4;
        return imu_module_init_result;
    }

    imu_service_heap_free_min = 0U;
    imu_module_init_result    = 0;
    return imu_module_init_result;
}

extern "C" void imu_module_tick_isr(void)
{
    using namespace imu_module;

    if (!s_ins_started)
    {
        return;
    }
    if (++s_tick_div >= config::kPublishPeriodMs)
    {
        s_tick_div = 0U;
        ++imu_module_tick_count;
        if (s_cap_due)
        {
            ++imu_module_tick_overrun;
        }
        s_cap_due = true;
    }
}

extern "C" void imu_module_poll(void)
{
    using namespace imu_module;

    if (!s_ins_started)
    {
        return;
    }
    ++imu_module_poll_count;

    if (s_cap_due)
    {
        s_cap_due = false;
        const bool got_samples = capture::capture_once();
        const bool stale =
            (static_cast<uint32_t>(HAL_GetTick() - s_last_algo_tick) >= config::kSampleStaleMs);
        if (got_samples || stale)
        {
            s_algo_due = true;
        }
    }
    else if (s_algo_due)
    {
        s_algo_due       = false;
        s_last_algo_tick = HAL_GetTick();
        if (fusion::fuse_once())
        {
            const uint32_t cur_seq = publisher::mode_seq();
            if (cur_seq != s_last_mode_seq)
            {
                s_last_mode_seq = cur_seq;
                s_rate_accum    = 0U;
            }
            if (publisher::report_mode() == protocol::report_mode_t::active)
            {
                const uint16_t rate = publisher::report_rate_hz();
                if (rate >= config::kMaxReportRateHz)
                {
                    s_rate_accum = 0U;
                    s_pub_due    = true;
                }
                else if (rate > 0U)
                {
                    s_rate_accum = static_cast<uint16_t>(s_rate_accum + rate);
                    if (s_rate_accum >= config::kMaxReportRateHz)
                    {
                        s_rate_accum = static_cast<uint16_t>(s_rate_accum - config::kMaxReportRateHz);
                        s_pub_due    = true;
                    }
                }
            }
        }
    }
    else if (s_pub_due)
    {
        s_pub_due = false;
        ++imu_module_pub_due_count;
        publisher::publish_once();
    }
    else
    {
        publisher::poll();
    }
}
