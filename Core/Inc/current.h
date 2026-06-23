#ifndef __CURRENT_H
#define __CURRENT_H

#include "main.h"
#include <math.h>

/* ======================== 电流采样参数 ======================== */

/**
 * 硬件参数
 *   电流采样芯片: INA240A2PWR (增益 50V/V)
 *   采样电阻: 10mΩ (0.01Ω)
 *   两路 ADC: PA4 → U 相, PA5 → V 相
 *   Ic = -(Ia + Ib)
 *
 * INA240 输出:
 *   零电流时: Vout = V_ref/2 = 1.65V → ADC ≈ 2048
 *   电流每增加 1A: Vout 变化 1A × 0.01Ω × 50 = 0.5V
 *                → ADC 变化 0.5/3.3 × 4096 ≈ 621 LSB
 *   量程: ±3.1A (INA240 输出范围 0.1V~3.2V)
 */
#define ADC_REF_V       3.3f        // ADC 参考电压 (V)
#define ADC_RESOLUTION  4096.0f     // 12 位 ADC

#define SHUNT_RESISTOR  0.01f       // 采样电阻 10mΩ
#define AMP_GAIN        50.0f       // INA240A2PWR 固定增益 50V/V

// 转换系数: 1 ADC LSB = ? A
//   I = (adc_raw - offset_raw) × LSB_TO_AMPS
#define LSB_TO_AMPS     (ADC_REF_V / ADC_RESOLUTION / SHUNT_RESISTOR / AMP_GAIN)
//   = 3.3 / 4096 / 0.01 / 50 = 0.00161 A/LSB
//   反过来: 1A ≈ 621 LSB

/* ======================== 结构体 ======================== */

typedef struct {
    float a;         // A 相电流 (A)
    float b;         // B 相电流 (A)
    float c;         // C 相电流 (A)
} PhaseCurrent;

/* ======================== 函数声明 ======================== */

/**
 * 初始化电流采样
 *   启动 ADC，等待 TIM8 TRGO 触发转换
 */
void Current_Init(void);

/**
 * 校准零位偏移
 *   电机静止时，读 ADC 并记录偏移量
 *   正常运行时减去这个偏移
 */
void Current_Calibrate(void);

/**
 * 读取三相电流
 *   从 ADC 寄存器读取最新转换值
 *   转换为实际电流值 (A)
 * @return 三相电流结构体 (Ia, Ib, Ic)
 */
PhaseCurrent Current_GetPhaseCurrents(void);

/**
 * 获取上次读到的电流 (不用重复读 ADC)
 * @return 三相电流
 */
PhaseCurrent Current_GetLast(void);

#endif
