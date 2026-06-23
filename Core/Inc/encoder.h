#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"
#include <math.h>

/* ======================== 编码器参数 ======================== */

/**
 * 编码器线数 (PPR — Pulse Per Revolution)
 *   编码器转一圈输出多少个脉冲
 *   ABZ 编码器常见值: 400, 1000, 2500, 4096 等
 *   ⚠ 根据你的电机编码器型号修改！
 *
 * TIM4 配置为 TI12 模式 (双沿捕获两个通道)
 *   所以实际分辨率 = PPR × 4
 */
#define ENCODER_PPR         1024        // MT6701 默认 1024 线
#define ENCODER_CPR         (ENCODER_PPR * 4)  // 4倍频后每圈计数值

/**
 * 电机极对数 (Pole Pairs)
 *   对于 FOC，电角度 = 机械角度 × 极对数
 *   如果你的电机是 14 极 (7对极)，这里填 7
 *   ⚠ 根据你的电机修改！
 */
#define MOTOR_POLE_PAIRS    7

/* ======================== 函数声明 ======================== */

/**
 * 初始化编码器
 *   复位 TIM4 计数器并启动编码器接口
 */
void Encoder_Init(void);

/**
 * 获取 TIM4 原始计数值
 * @return 当前计数值 (uint16_t, 0~65535)
 *   注意: 这是硬件寄存器原始值，会自然回绕
 *   65535+1 → 0，0-1 → 65535
 *   想判断正转/反转请用 Encoder_GetSpeed() 的正负
 */
uint16_t Encoder_GetCount(void);

/**
 * 计算机械角度
 *   angle = count / CPR × 2π
 * @return 机械角度 (rad), 范围 [0, 2π)
 */
float Encoder_GetMechanicalAngle(void);

/**
 * 计算电角度
 *   elec_angle = mech_angle × pole_pairs
 *   用于 FOC 的 Park/反 Park 变换
 * @return 电角度 (rad), 范围 [0, 2π)
 */
float Encoder_GetElectricalAngle(void);

/**
 * 设置编码器零位偏移 (机械角度, rad)
 *   对齐后调用: 让 encoder_mech - offset = 电机 d 轴 0°
 * @param offset_rad 机械角度偏移 (rad)
 */
void Encoder_SetOffset(float offset_rad);

/**
 * 获取当前转速
 * @return 转速 (rad/s)
 */
float Encoder_GetSpeed(void);

/**
 * 更新转速 (放在定时器中断中调用)
 *   使用 M 法测速: 固定时间窗口内统计脉冲数
 *   需要在 1kHz 中断中每 1ms 调用一次
 */
void Encoder_SpeedUpdate(void);

/**
 * 复位编码器计数值
 */
void Encoder_Reset(void);

#endif
