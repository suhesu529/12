/*
 * foc.c — 从零手写 FOC
 *
 * ===== 信号流 (从电压到 PWM) =====
 *
 *   DQ(给定 Vd, Vq)
 *      │   ↓ 反 Park (用电角度 θ)
 *   αβ(Vα, Vβ)
 *      │   ↓ 反 Clark (等幅值变换)
 *   三相电压 Va, Vb, Vc
 *      │   ↓ 归一化 ÷V_BUS + 中点偏置 + 限幅
 *   占空比 duty_a/b/c  (0.0 ~ 1.0)
 *      │   ↓ 映射到 ARR
 *   TIM8 CCR 值
 *      │   ↓ 硬件自动输出 (中心对齐 PWM)
 *   互补 PWM → 三相逆变器 → M2 电机
 *
 * ===== 电流反馈流 =====
 *
 *   Ia, Ib (ADC 采样)
 *      │   ↓ Clark 变换
 *   Iα, Iβ (两相静止)
 *      │   ↓ Park 变换 (用 θ)
 *   Id, Iq (两相旋转)
 *
 * ===== 为什么要用这么多坐标系? =====
 *   我们想控制电机像控制直流电机一样简单
 *   在 dq 坐标系下: Id=励磁, Iq=转矩, 都是直流量
 *   这样就可以用 PI 控制器精确控制了
 */

#include "foc.h"
#include "tim.h"       // htim8 在此定义

/* ================================================================
 * 1. 反 Park 变换
 * ================================================================
 *
 * 物理意义:
 *   将和转子一起旋转的 dq 电压投影回静止的 αβ 坐标系
 *   这样静止的定子绕组才能产生对应的磁场
 *
 * 公式推导:
 *   [Vα]   =   [cosθ  -sinθ] [Vd]
 *   [Vβ]       [sinθ   cosθ] [Vq]
 *
 * 开环简化:
 *   设定 Vd = 0（我们不想产生额外的磁场去磁）
 *   则: Vα = -Vq·sinθ,  Vβ = Vq·cosθ
 *   合成电压矢量幅值 = Vq，与 α 轴夹角 = θ + 90°
 */
AlphaBeta InvPark(DQ dq, float theta)
{
    AlphaBeta ab;
    float c = cosf(theta);
    float s = sinf(theta);

    ab.alpha = dq.d * c - dq.q * s;
    ab.beta  = dq.d * s + dq.q * c;
    return ab;
}

/* ================================================================
 * 2. Clark 变换:  ABC (三相静止) → αβ (两相静止)
 * ================================================================
 *
 * 把三相信号简化为两相正交信号
 *
 * 公式 (等幅值变换):
 *   Iα = Ia
 *   Iβ = (Ia + 2×Ib) / √3
 *
 * 推导:
 *   三相电流关系: Ia + Ib + Ic = 0 (基尔霍夫)
 *   所以 Ic = -(Ia + Ib)
 *   代入 Iβ = (Ia - Ic) / √3 = (Ia + Ia + Ib) / √3
 *           = (Ia + 2×Ib) / √3
 *
 * 物理理解:
 *   Iα = 沿 A 相方向的电流分量
 *   Iβ = 超前 A 相 90° 的电流分量
 *   两个正交量就能完全描述三相电流
 */
AlphaBeta Clark(float ia, float ib)
{
    AlphaBeta ab;
    ab.alpha = ia;
    ab.beta  = (ia + 2.0f * ib) * 0.57735027f;  // 1/√3 ≈ 0.57735
    return ab;
}

/* ================================================================
 * 3. Park 变换:  αβ (静止) → dq (旋转)
 * ================================================================
 *
 * 把静止的两相信号投影到和转子同步旋转的坐标系
 * 和反 Park 互为逆运算 (矩阵互逆, 且互为转置)
 *
 * 公式:
 *   [Id]   =  [ cosθ   sinθ ] [Iα]
 *   [Iq]      [-sinθ   cosθ ] [Iβ]
 *
 * 物理理解:
 *   Id = 励磁分量 (和转子磁场同向, 产生磁通)
 *   Iq = 转矩分量 (超前转子 90°, 产生转矩)
 *
 * 开环时 Id 应该 ≈ 0, Iq 正比于负载
 */
DQ Park(AlphaBeta ab, float theta)
{
    DQ dq;
    float c = cosf(theta);
    float s = sinf(theta);

    dq.d =  ab.alpha * c + ab.beta * s;
    dq.q = -ab.alpha * s + ab.beta * c;
    return dq;
}

/* ================================================================
 * 4. SVPWM (空间矢量脉宽调制)
 * ================================================================
 *
 * 这里的实现实际是 "反 Clark + 归一化" 的简化 SVPWM
 * 没有做标准 SVPWM 的扇区判断和矢量合成
 * 对于学习阶段已经足够，效果和标准 SVPWM 等价
 *
 * 反 Clark 变换 (等幅值):
 *   将两相 αβ 还原回三相 ABC
 *   Va = Vα
 *   Vb = -½·Vα + (√3/2)·Vβ
 *   Vc = -½·Vα - (√3/2)·Vβ
 *   其中 √3/2 ≈ 0.8660254
 *
 * 占空比计算:
 *   电压范围: [-V_BUS/2, +V_BUS/2] 对应 [-0.5, +0.5] 归一化
 *   → 加 0.5 偏置得到 0.0 ~ 1.0 占空比
 *   例: 0V 输出 → duty = 0.5 → CCR = ARR/2 = 199 (50% 占空比)
 *
 * 限幅:
 *   超出 [0,1] 的占空比会导致逆变器进入非线性区
 *   简单截断 (饱和处理)
 */
void SVPWM(AlphaBeta ab)
{
    /* ---- Step 1: 反 Clark (αβ → 三相电压) ---- */
    float va = ab.alpha;
    float vb = -0.5f * ab.alpha + 0.8660254f * ab.beta;
    float vc = -0.5f * ab.alpha - 0.8660254f * ab.beta;

    /* ---- Step 2: 电压 → 占空比 ---- */
    float duty_a = va / V_BUS + 0.5f;
    float duty_b = vb / V_BUS + 0.5f;
    float duty_c = vc / V_BUS + 0.5f;

    /* ---- Step 3: 限幅 [0, 1] ---- */
    if (duty_a > 1.0f) duty_a = 1.0f;
    if (duty_a < 0.0f) duty_a = 0.0f;
    if (duty_b > 1.0f) duty_b = 1.0f;
    if (duty_b < 0.0f) duty_b = 0.0f;
    if (duty_c > 1.0f) duty_c = 1.0f;
    if (duty_c < 0.0f) duty_c = 0.0f;

    /* ---- Step 4: 写 CCR (中心对齐模式) ---- */
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, (uint16_t)(duty_a * PWM_PERIOD));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, (uint16_t)(duty_b * PWM_PERIOD));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, (uint16_t)(duty_c * PWM_PERIOD));
}

/* ================================================================
 * 5. 启动三相 PWM
 * ================================================================
 */
void FOC_PWM_Start(void)
{
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);   // PC6 — M2_U
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);   // PC7 — M2_V
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);   // PC8 — M2_W
}
