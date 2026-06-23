#ifndef __FOC_H
#define __FOC_H

#include "main.h"
#include <math.h>

/* ======================== 坐标系结构体 ======================== */

/**
 * αβ 静止坐标系
 *   alpha — 与 A 相绕组轴线重合
 *   beta  — 超前 alpha 90°（正交）
 */
typedef struct {
    float alpha;
    float beta;
} AlphaBeta;

/**
 * dq 旋转坐标系（与转子同步旋转）
 *   d — 直轴，与转子磁链方向对齐
 *   q — 交轴，超前 d 轴 90°，产生转矩
 */
typedef struct {
    float d;
    float q;
} DQ;

/* ======================== 硬件参数 ======================== */

#define V_BUS       12.0f       // 母线电压 (V)   — 根据你的电源改
#define PWM_PERIOD  399         // TIM8 ARR 值   — 由 CubeMX 生成

/* ======================== 函数声明 ======================== */

/**
 * 反 Park 变换:  dq → αβ
 *   将同步旋转坐标系下的电压映射到静止坐标系
 *   公式:
 *     Vα = Vd·cosθ - Vq·sinθ
 *     Vβ = Vd·sinθ + Vq·cosθ
 *
 * @param dq    d/q 轴电压命令
 * @param theta 当前电角度 (rad)
 * @return      α/β 轴电压
 */
AlphaBeta InvPark(DQ dq, float theta);

/**
 * Clark 变换:  ABC → αβ (三相静止 → 两相静止)
 *   把三相电流 Ia, Ib 简化为两相正交 Iα, Iβ
 */
AlphaBeta Clark(float ia, float ib);

/**
 * Park 变换:  αβ → dq (两相静止 → 旋转)
 *   把静止的 Iα,Iβ 投影到转子同步旋转坐标系
 */
DQ Park(AlphaBeta ab, float theta);

/**
 * SVPWM (空间矢量脉宽调制):
 *   1) αβ → 三相电压 Va, Vb, Vc (反 Clark)
 *   2) 归一化为占空比 (0.0 ~ 1.0)
 *   3) 限幅后写入 TIM8 CCR 寄存器
 *
 * @param ab  α/β 轴电压
 */
void SVPWM(AlphaBeta ab);

/**
 * 启动 M2 电机三相 PWM 输出
 *   TIM8_CH1 → PC6 → M2_U
 *   TIM8_CH2 → PC7 → M2_V
 *   TIM8_CH3 → PC8 → M2_W
 */
void FOC_PWM_Start(void);

#endif
