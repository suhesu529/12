/*
 * encoder.c — 编码器驱动 (阶段 2: 编码器测速)
 *
 * ===== 硬件 =====
 *   TIM4_CH1 — PB6 (ABZ_A)
 *   TIM4_CH2 — PB7 (ABZ_B)
 *   编码器模式: TI12 (双沿捕获双通道 → 4倍频)
 *
 * ===== 原理 =====
 *   ABZ 编码器输出两路正交方波 (A, B)
 *   相位差 90° → TIM4 硬件自动判断正反转
 *   A 超前 B = 正转, B 超前 A = 反转
 *
 *   TIM4 计数器自动加减，我们只需读 CNT 寄存器
 *
 * ===== 角度计算 (修正: 圈内位置) =====
 *   TIM4 是 16 位计数器 (0~65535)，会一直累加直到溢出回零
 *   不能直接拿 count × (2π/CPR) 算角度，否则 count 累积几千就乱套了
 *
 *   正确做法: 只取"圈内位置"
 *     position = count % CPR    ← 取余数，丢掉整圈数
 *     angle    = position / CPR × 2π
 *
 *   例: count = 50000, CPR = 1600
 *       50000 ÷ 1600 = 31 圈 余 400
 *       position = 400
 *       angle    = 400/1600 × 2π = π/2 = 90°
 *
 * ===== 为什么不能用 int16_t？=====
 *   int16_t 范围 -32768~32767
 *   当 count > 32767，转为 int16_t 就变成负数
 *   例: count = 50000 → (int16_t)50000 = -15536 ← 错了！
 *   所以用 uint16_t 保留原始值
 *
 * ===== 速度计算 (M法) =====
 *   固定时间窗口 ΔT (10ms) 内统计脉冲增量 ΔCNT
 *   转速 = ΔCNT / (CPR × ΔT)  (转/秒)
 *        = ΔCNT / CPR / ΔT × 2π  (rad/s)
 */

#include "encoder.h"
#include "tim.h"       // htim4

// ============================================================
// 静态变量 (只在本文件中使用)
// ============================================================

static float offset_mech = 0.0f;     // 零位偏移 (机械角度 rad, 对齐后设定)
static uint16_t prev_count = 0;      // 上次采样计数值 (uint16_t, 0~65535)
static float speed_radps = 0.0f;     // 当前转速 (rad/s)
static uint8_t speed_tick = 0;       // 采样累加器 (每10次=10ms)

// ============================================================
// 初始化
// ============================================================

void Encoder_Init(void)
{
    // 计数器清零
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    // 启动编码器接口
    //   TIM_CHANNEL_ALL: 同时启动 CH1 和 CH2
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    // 初始化测速变量
    prev_count = 0;
    speed_radps = 0.0f;
    speed_tick = 0;
}

// ============================================================
// 读取原始计数值 (uint16_t, 不会变成负数)
// ============================================================

uint16_t Encoder_GetCount(void)
{
    /*
     * __HAL_TIM_GET_COUNTER 返回 uint16_t (0~65535)
     * 注意: 65535 再正向加 1 会溢出回 0，反向减 1 会回 65535
     * 这就是 16 位计数器的自然回绕，正常现象
     */
    return __HAL_TIM_GET_COUNTER(&htim4);
}

// ============================================================
// 计算机械角度 [0, 2π)  — 只取一圈内的位置
// ============================================================

float Encoder_GetMechanicalAngle(void)
{
    uint16_t raw = Encoder_GetCount();

    /*
     * 关键修正: 用 % CPR 取余数，只保留一圈内的相对位置
     *
     * 为什么?
     *   电机转了很多圈后，count 可能累积到好几万甚至溢出回零
     *   但我们只关心"当前在第几度"，不关心"总共转了几圈"
     *
     *   count % CPR  = 把整圈数丢掉，只留余数
     *   例: CPR = 1600
     *     count = 0     → 0 % 1600 = 0     (0°)
     *     count = 400   → 400 % 1600 = 400  (90°)
     *     count = 1600  → 1600 % 1600 = 0   (又回到 0°)
     *     count = 50000 → 50000 % 1600 = 400 (90°，第31圈)
     *
     * 注意: 反向旋转时，65535→0 的回绕边界会有小误差
     *       因为 65536 不是 1600 的整数倍
     *       但对于 FOC 学习阶段已经够用
     */
    uint16_t pos = raw % ENCODER_CPR;

    // 角度 = 圈内位置 / 每圈计数值 × 2π
    float angle = (float)pos / (float)ENCODER_CPR * 2.0f * 3.14159f;

    return angle;  // 范围 [0, 2π)，永远不会出现几千度
}



// ============================================================
// 设置零位偏移 (对齐后用)
// ============================================================

void Encoder_SetOffset(float offset_rad)
{
    offset_mech = offset_rad;
}

// ============================================================
// 计算电角度 [0, 2π) — 减去零位偏移
// ============================================================

float Encoder_GetElectricalAngle(void)
{
    /*
     * 电角度 = (机械角度 - 偏移) × 极对数
     *
     * 为什么减偏移?
     *   编码器装在轴上, 0° 不一定对齐电机 N 极
     *   对齐步骤: 给 Vd 电压 → 转子转到 d 轴 → 读编码器
     *   这个读数就是偏移量, 以后每次减去它
     *
     * 对齐后:
     *   编码器机械 0° = 电机 d 轴 0°
     *   Vq 永远精确加在 q 轴上 → 最大转矩
     */
    float mech = Encoder_GetMechanicalAngle();
    float corrected = mech - offset_mech;
    if (corrected < 0.0f) corrected += 6.28318f;

    float elec = corrected * MOTOR_POLE_PAIRS;
    elec = fmodf(elec, 6.28318f);
    if (elec < 0.0f) elec += 6.28318f;
    return elec;
}

// ============================================================
// 获取当前转速
// ============================================================

float Encoder_GetSpeed(void)
{
    return speed_radps;
}

// ============================================================
// 速度更新 (M法测速, 1kHz中断中每 1ms 调用)
// ============================================================

void Encoder_SpeedUpdate(void)
{
    /*
     * M 法 (测频法) 原理:
     *   在固定时间 ΔT 内统计脉冲数 M
     *   转速 = M / (CPR × ΔT)
     *
     * 这里:
     *   ΔT = 10ms (1kHz 中断 × 10 次)
     *   M = current_count - prev_count
     *
     *   转速 (rad/s) = M / CPR / 0.01s × 2π
     *
     * 注意计数回绕:
     *   如果 curr < prev (回绕了), 要加上 65536 再减
     *   delta = (65536 - prev) + curr
     *
     * 优点: 转速高时精度好
     * 缺点: 转速低时 (<1Hz) 误差大 (几个脉冲/10ms)
     *       后续可加 T 法作为补充
     */
    speed_tick++;
    if (speed_tick >= 10)           // 每 10ms 计算一次
    {
        speed_tick = 0;

        uint16_t curr = Encoder_GetCount();

        /*
         * 计算差值，处理 16 位回绕
         *
         * 正向: curr > prev → delta = curr - prev (正值)
         * 反向: curr < prev → 回绕了!
         *   delta = (65536 - prev) + curr
         *   以 uint16_t 运算: (0 - prev) + curr = (65536-prev) + curr
         *   直接用 uint16_t 减法也会自动回绕得到正确结果
         *
         * 例1 (正向): prev=100, curr=120 → delta=20 ✓
         * 例2 (回绕): prev=65530, curr=10 → delta=16 ✓
         *   因为 (uint16_t)(10 - 65530) = 16
         */
        uint16_t delta_u = curr - prev_count;  // uint16_t 自动处理回绕
        int16_t delta = (int16_t)delta_u;      // 转 signed 识别正反

        /*
         * delta 的范围?
         *   10ms 内最大安全 delta = 32767 (int16_t 正数上限)
         *   对应转速 = 32767/1600/0.01 = 2048 圈/秒
         *   你的电机跑不到这么快，所以安全
         */
        prev_count = curr;

        // 速度 (rad/s) = delta / CPR × 2π / 0.01
        speed_radps = (float)delta / (float)ENCODER_CPR
                    * 2.0f * 3.14159f / 0.01f;
    }
}

// ============================================================
// 复位编码器
// ============================================================

void Encoder_Reset(void)
{
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    prev_count = 0;
    speed_radps = 0.0f;
    speed_tick = 0;
}
