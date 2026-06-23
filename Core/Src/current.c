/*
 * current.c — 电流采样 (注入组模式)
 *
 * ===== 为什么用注入组 =====
 *   常规组 (Regular Group) 被 CubeMX 配成 TIM8 TRGO 触发
 *   我们不碰它, 另外用注入组 (Injected Group) 软件触发
 *   注入组有自己的数据寄存器, 不影响常规组
 *
 * ===== 用法 =====
 *   Current_Init():  配置注入组 (CH4, CH5)
 *   Current_Read():  TIM3 中断里调用, 软件触发注入转换
 *                    等转换完, 读 JDR1 (CH4) + JDR2 (CH5)
 *                    每次耗时 ~3µs
 *
 * ===== 寄存器 =====
 *   ADC_JSQR:  注入序列 (JL=2次转换, JSQ1=CH4, JSQ2=CH5)
 *   ADC_CR2:   JSWSTART 启动注入转换
 *   ADC_SR:    JEOC 注入转换完成标志
 *   ADC_JDR1:  第一个注入通道结果 (CH4)
 *   ADC_JDR2:  第二个注入通道结果 (CH5)
 */

#include "current.h"
#include "adc.h"

static int16_t offset_raw_a = 0;
static int16_t offset_raw_b = 0;
static PhaseCurrent last_current = {0, 0, 0};

void Current_Init(void)
{
    // ---- 开启 ADC 电源 (CubeMX 没开) ----
    ADC1->CR2 |= ADC_CR2_ADON;
    for (volatile int i = 0; i < 1000; i++);  // 等稳定

    // ---- 配置注入组 ----
    // JL=1 (2次注入转换), JSQ1=CH4, JSQ2=CH5
    // 注入组用软件触发, 不依赖外部事件
    ADC1->JSQR = (1UL << 20) |              // JL = 1 (2 channels)
                 (ADC_CHANNEL_4 << 0) |     // JSQ1 = CH4 (4)
                 (ADC_CHANNEL_5 << 5);      // JSQ2 = CH5 (5)
}

void Current_Calibrate(void)
{
    const int N = 50;
    uint32_t sum_a = 0, sum_b = 0;

    for (int i = 0; i < N; i++)
    {
        // 软件触发注入转换
        ADC1->CR2 |= ADC_CR2_JSWSTART;

        // 等 JEOC (带超时, 防死锁)
        uint32_t timeout = 10000;
        while (!(ADC1->SR & ADC_SR_JEOC))
        {
            if (--timeout == 0) break;
        }

        // 读结果
        uint16_t ra = ADC1->JDR1;
        uint16_t rb = ADC1->JDR2;

        sum_a += ra;
        sum_b += rb;

        HAL_Delay(2);
    }

    offset_raw_a = (int16_t)(sum_a / N);
    offset_raw_b = (int16_t)(sum_b / N);
}

PhaseCurrent Current_GetPhaseCurrents(void)
{
    PhaseCurrent cur;

    // 软件触发注入转换
    ADC1->CR2 |= ADC_CR2_JSWSTART;

    // 等 JEOC (带超时)
    uint32_t timeout = 10000;
    while (!(ADC1->SR & ADC_SR_JEOC))
    {
        if (--timeout == 0) break;
    }

    // 读结果
    uint16_t ra = ADC1->JDR1;
    uint16_t rb = ADC1->JDR2;

    cur.a = (float)((int16_t)ra - offset_raw_a) * LSB_TO_AMPS;
    cur.b = (float)((int16_t)rb - offset_raw_b) * LSB_TO_AMPS;
    cur.c = -(cur.a + cur.b);

    last_current = cur;
    return cur;
}

PhaseCurrent Current_GetLast(void)
{
    return last_current;
}
