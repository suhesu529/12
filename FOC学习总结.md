# FOC 无刷电机驱动 — 完整学习总结

> 作者: SimpleFOC 学习者
> 平台: STM32F407VET6 (168MHz) | CubeMX 6.17.0 | CMake + arm-none-eabi-gcc
> 硬件: 三相逆变器 + INA240A2PWR(50倍增益) + 10mΩ 采样电阻 + ABZ 编码器 + OLED
> 代码量: 约 1500 行手写 (foc.c / encoder.c / current.c / main.c)

---

## 目录

1. [项目完整流程图](#1-项目完整流程图)
2. [外设配置详解](#2-外设配置详解)
3. [阶段 1: 开环 V/f 控制](#3-阶段-1-开环-vf-控制)
4. [阶段 2: 编码器测速](#4-阶段-2-编码器测速)
5. [阶段 3: 编码器闭环角度 (电子换相)](#5-阶段-3-编码器闭环角度-电子换相)
6. [阶段 4: 电流采样](#6-阶段-4-电流采样)
7. [阶段 5: Clark + Park 变换](#7-阶段-5-clark--park-变换)
8. [阶段 6: 电流环 PI 控制](#8-阶段-6-电流环-pi-控制)
9. [参数推导过程](#9-参数推导过程)
10. [公式推导](#10-公式推导)
11. [串口数据分析与调试](#11-串口数据分析与调试)
12. [面试题与答案](#12-面试题与答案)
13. [后续深入学习方向](#13-后续深入学习方向)

---

## 1. 项目完整流程图

### 1.1 上电初始化流程

```text
HAL_Init()
SystemClock_Config()
    │ HSI(16MHz) → PLL(x21) → SYSCLK=168MHz
    │ APB1=42MHz  APB2=84MHz  APB1_TIM=84MHz  APB2_TIM=168MHz
    │
MX_GPIO_Init()       ─  GPIO 初始化
MX_I2C2_Init()       ─  I2C2 (磁编码器)
MX_I2C3_Init()       ─  I2C3 (OLED)
MX_TIM1_Init()       ─  TIM1 (M1 三相 PWM, 预留)
MX_TIM8_Init()       ─  TIM8 (M2 三相 PWM, 中心对齐 210kHz)
MX_USART1_UART_Init()─  USART1 (串口 115200)
MX_TIM3_Init()       ─  TIM3 (FOC 控制中断 1kHz)
MX_TIM4_Init()       ─  TIM4 (编码器输入)
MX_ADC1_Init()       ─  ADC1 (电流采样, TIM8 TRGO 触发)
    │
FOC_PWM_Start()      ─  TIM8 CH1/CH2/CH3 输出 PWM
PE15 拉高            ─  使能 M2 驱动芯片
OLED_Init()          ─  OLED 显示初始化
Encoder_Init()       ─  TIM4 编码器启动
Current_Init()       ─  ADC1 注入组配置
Current_Calibrate()  ─  电流零位校准
HAL_TIM_Base_Start_IT(&htim3) ─ TIM3 中断启动
    │
    ▼
进入主循环 while(1): OLED 刷新
```

### 1.2 主中断 (TIM3, 1kHz)

```text
TIM3 中断 (每 1ms)
│
├─ 启动状态机
│   ├─ mode 0: SPIN  正转扫频 1s   θ 从 270°→630°
│   ├─ mode 1: BACK  反转扫频 1s   θ←(消回差)
│   ├─ mode 2: AL1   第1次对齐 1.2s 读编码器→offset_1
│   ├─ mode 3: SPN2  再转一圈      换位置
│   ├─ mode 4: AL2   第2次对齐 1.2s 读编码器→offset_2
│   ├─ mode 5: LOCK  取平均偏移    θ = Encoder_GetElectricalAngle()
│   └─ 启动阶段:  Vd=0, Vq=手动 (开环)
│
├─ 电流环 PI (仅 LOCK 模式)
│   ├─ Clark( Ia, Ib) → Iα, Iβ
│   ├─ Park( Iα, Iβ, θ) → Id, Iq
│   ├─ Id PI:  err=0-Id → Vd
│   └─ Iq PI:  err=iq_target-Iq → Vq
│
├─ DQ → InvPark → SVPWM → TIM8 CCR
│   └─ 电机转动
│
├─ 电流采样 (注入组 JSWSTART)
│   └─ Ia = JDR1, Ib = JDR2
│
└─ 编码器测速 (每 10ms)
    └─ speed = Δcount / CPR / 0.01s
```

### 1.3 信号流 (完整 FOC 链路)

```text
  电流采样                    控制环                   输出
Ia, Ib ──→ Clark ──→ Iα, Iβ ──→ Park ──→ Id, Iq
                                            │
                                   Id_ref=0 │ Iq_ref=目标
                                     ↓       ↓
                                   PI(d)   PI(q)
                                     ↓       ↓
                                    Vd      Vq
                                            │
                              InvPark(θ) ←──┘
                                            ↓
                                        Vα, Vβ
                                            ↓
                                        SVPWM
                                            ↓
                                    TIM8 CCR → 逆变器 → 电机
```

---

## 2. 外设配置详解

### 2.1 TIM8 — M2 三相 PWM (210kHz 中心对齐)

```c
// 配置参数 (CubeMX 生成)
htim8.Instance = TIM8;
htim8.Init.Prescaler = 0;                  // 不分频, 168MHz
htim8.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
htim8.Init.Period = 399;                   // ARR=399
// PWM 频率 = 168MHz / (399+1) / 2 = 210kHz
// 中心对齐模式下, 计数器 0→399→0 为一个周期
// CH1 高电平时间 = CCR / ARR

// 通道映射
TIM8_CH1 → PC6  → M2_U
TIM8_CH2 → PC7  → M2_V
TIM8_CH3 → PC8  → M2_W

// SVPWM 写入
__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, duty_a * 399);
__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, duty_b * 399);
__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, duty_c * 399);

// 中心对齐模式下, 50% 占空比 → CCR = ARR/2 = 199.5 → 199
```

### 2.2 TIM3 — FOC 控制中断 (1kHz)

```c
htim3.Instance = TIM3;
htim3.Init.Prescaler = 83;                 // 84MHz/(83+1) = 1MHz
htim3.Init.Period = 999;                   // 1MHz/(999+1) = 1kHz
// 注意: TIM3 挂在 APB1 上, 时钟 = APB1_TIM = 84MHz
// (APB1 prescaler=4 ≠ 1, 所以 timer clock = APB1×2)
```

### 2.3 TIM4 — ABZ 编码器输入

```c
htim4.Instance = TIM4;
htim4.Init.Period = 65535;                 // 16 位最大值
// 编码器模式 TI12: 双沿捕获双通道 → 4 倍频
// 编码器物理线数 PPR = 1024
// 实际分辨率 = 1024 × 4 = 4096 CPR

// 引脚
TIM4_CH1 → PB6 (ABZ_A)
TIM4_CH2 → PB7 (ABZ_B)

// A 超前 B → 计数器递增 (正转)
// B 超前 A → 计数器递减 (反转)
// 计数器自动加减, 硬件判断方向
```

### 2.4 ADC1 — 电流采样 (注入组)

```c
// CubeMX 配置 (常规组, 我们没在用)
ADC1_IN4 → PA4 (U 相电流)
ADC1_IN5 → PA5 (V 相电流)
触发: TIM8 TRGO (update event)
扫描模式: 使能, 2 通道
分辨率: 12 位 (0~4095)
采样时间: 28 个 ADC 时钟周期
ADC 时钟: APB2/4 = 84MHz/4 = 21MHz
每通道转换时间 = 28/21MHz ≈ 1.33µs

// 我们改为注入组, 软件触发
ADC1->CR2 |= ADC_CR2_ADON;            // ADC 上电
ADC1->JSQR = (1<<20) |                // JL=1 (2 次注入转换)
             (ADC_CHANNEL_4 << 0) |   // JSQ1 = CH4
             (ADC_CHANNEL_5 << 5);    // JSQ2 = CH5

// 每次读取
ADC1->CR2 |= ADC_CR2_JSWSTART;       // 软件触发
while (!(ADC1->SR & ADC_SR_JEOC));   // 等转换完
ra = ADC1->JDR1;                      // CH4 结果
rb = ADC1->JDR2;                      // CH5 结果
```

### 2.5 USART1 — 串口调试

```c
// 引脚
USART1_TX → PA9
USART1_RX → PA10

// 参数
波特率: 115200
数据位: 8
停止位: 1
校验: 无

// printf 重定向
int __io_putchar(int ch) {
    HAL_UART_Transmit(&huart1, (uint8_t*)&ch, 1, HAL_MAX_DELAY);
    return ch;
}
```

### 2.6 OLED (I2C 模拟, 江协科技驱动)

```c
// 引脚 (I2C 模拟/bit-bang)
SCL → PA8
SDA → PC9

// 分辨率
128 × 64 像素

// 接口函数
OLED_Init()              // 初始化
OLED_Clear()             // 清屏
OLED_ShowString(x,y,str) // 显示字符串
OLED_Printf(x,y,fmt,...) // 格式化打印
OLED_ShowFloatNum(...)   // 浮点数
OLED_DrawLine()          // 画线
OLED_DrawRectangle()     // 画矩形
OLED_Update()            // 刷新到屏幕

// 布局
行0 (y=0):   "FOC PHASE 6         LOCK"    ← 8×16 标题+状态
行1 (y=18):  "A:045  Tq:0.30A"             ← 角度+目标电流
行2 (y=34):  "Id:0.00 Iq:0.22"             ← 电流
行3 (y=50):  ████████████░░░░░░░░░░░░░     ← 角度进度条
```

---

## 3. 阶段 1: 开环 V/f 控制

### 3.1 完整代码 (foc.c)

```c
/*
 * 反 Park 变换:  dq → αβ
 *
 * 为什么需要?
 *   dq 坐标系和转子一起旋转, 我们算出来的 Vd, Vq 是旋转的
 *   但定子绕组是静止的, 需要投影到静止 αβ 坐标系才能输出
 *
 * 公式推导:
 *   [Vα]   =   [cosθ  -sinθ] [Vd]
 *   [Vβ]       [sinθ   cosθ] [Vq]
 *
 * 开环简化 (Vd=0):
 *   Vα = -Vq·sinθ
 *   Vβ =  Vq·cosθ
 *   合成电压矢量幅值 = Vq, 角度 = θ + 90°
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
```

```c
/*
 * SVPWM (空间矢量脉宽调制)
 *
 * 这里用的是简化版: 反 Clark + 归一化
 * 标准 SVPWM 需要 6 扇区判断 + 矢量合成, 效果等价
 *
 * 反 Clark:  αβ → 三相电压
 *   Va = Vα
 *   Vb = -½·Vα + (√3/2)·Vβ
 *   Vc = -½·Vα - (√3/2)·Vβ
 *
 * 占空比:  voltage / V_BUS + 0.5
 *   0V → duty = 0.5 (50%, 电机不动)
 *   6V → duty = 1.0 (100%)    (V_BUS=12V)
 *  -6V → duty = 0.0 (0%)
 */
void SVPWM(AlphaBeta ab)
{
    // 反 Clark
    float va = ab.alpha;
    float vb = -0.5f * ab.alpha + 0.8660254f * ab.beta;
    float vc = -0.5f * ab.alpha - 0.8660254f * ab.beta;

    // 归一化
    float duty_a = va / V_BUS + 0.5f;
    float duty_b = vb / V_BUS + 0.5f;
    float duty_c = vc / V_BUS + 0.5f;

    // 限幅 [0, 1]
    if (duty_a > 1.0f) duty_a = 1.0f;
    // ...

    // 写 CCR
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, (uint16_t)(duty_a * PWM_PERIOD));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, (uint16_t)(duty_b * PWM_PERIOD));
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, (uint16_t)(duty_c * PWM_PERIOD));
}
```

### 3.2 TIM3 中断最简开环版本

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        /* 角度递增 (1 圈/秒) */
        angle += 6.28318f * 0.001f;
        if (angle > 6.28318f) angle -= 6.28318f;

        /* 电压命令 → SVPWM */
        DQ v_dq = {0.0f, Vq};      // Vd=0, Vq=油门
        AlphaBeta ab = InvPark(v_dq, angle);
        SVPWM(ab);
    }
}
```

### 3.3 关键理解

- 电机需要**旋转磁场** — 由 θ 连续变化产生
- **固定磁场**只会把转子吸到一个位置, 不会转
- Vd=0, Vq≠0 → 电压矢量始终超前 θ 90°, 随 θ 旋转
- 开环 = 不知道真实转子位置, 只是"猜"它在跟着转
- V/f 控制 = 电压和频率成正比 (压频比)

### 3.4 问题

- 负载重了转子跟不上磁场 → 失步
- 无法精确控制转矩和转速
- 效率低, 需要预留大电流裕量

---

## 4. 阶段 2: 编码器测速

### 4.1 完整代码 (encoder.c)

```c
/*
 * 获取机械角度 [0, 2π)
 *
 * 为什么用 % CPR?
 *   TIM4 是 16 位计数器 (0~65535)
 *   电机一直转, count 一直累加会溢出回零
 *   但角度只需要一圈内的位置
 *   count % CPR = 丢掉整圈数, 只保留[0, CPR-1]的余数
 *
 * 例: CPR = 4096, count = 50000
 *   50000 ÷ 4096 = 12圈 余 848
 *   角度 = 848/4096 × 360° = 74.5°
 */
float Encoder_GetMechanicalAngle(void)
{
    uint16_t raw = __HAL_TIM_GET_COUNTER(&htim4);
    uint16_t pos = raw % ENCODER_CPR;
    return (float)pos / (float)ENCODER_CPR * 6.28318f;
}

/*
 * 计算电角度 [0, 2π)
 *
 * 电角度 = (机械角度 - 偏移) × 极对数
 * 偏移量在对齐步骤中确定
 *
 * 为什么乘极对数?
 *   对 7 对极电机, 转子转一圈, 磁场变化 7 个周期
 *   所以电角度变化是机械角度的 7 倍
 *   机械 51.4° → 电角度 360°
 */
float Encoder_GetElectricalAngle(void)
{
    float mech = Encoder_GetMechanicalAngle();
    float corrected = mech - offset_mech;
    if (corrected < 0) corrected += 6.28318f;

    float elec = corrected * MOTOR_POLE_PAIRS;
    elec = fmodf(elec, 6.28318f);
    if (elec < 0) elec += 6.28318f;
    return elec;
}
```

### 4.2 M 法测速

```c
/*
 * M 法 (测频法) 原理:
 *   固定时间 ΔT = 10ms 内统计脉冲数 M
 *   转速 = M / (CPR × ΔT)  [转/秒]
 *
 * 每 1ms 调用一次 (在 TIM3 中断中)
 * 每 10 次 (10ms) 计算一次速度
 */
void Encoder_SpeedUpdate(void)
{
    speed_tick++;
    if (speed_tick >= 10) {
        speed_tick = 0;

        uint16_t curr = __HAL_TIM_GET_COUNTER(&htim4);
        /*
         * uint16_t 减法自动处理回绕:
         *   prev=65530, curr=10 → delta = 10-65530 = 16 ✓
         *   (因为 uint16_t 10-65530 溢出为 65546, 截断为 16)
         */
        uint16_t delta_u = curr - prev_count;
        int16_t delta = (int16_t)delta_u;
        prev_count = curr;

        // speed = delta / CPR × 2π / 0.01s
        speed_radps = (float)delta / ENCODER_CPR * 6.28318f / 0.01f;
    }
}
```

### 4.3 TIM4 编码器模式寄存器配置

```c
/*
 * TIM4 编码器模式配置 (CubeMX 生成)
 *
 * TIM_ENCODERMODE_TI12:
 *   同时使用 TI1 和 TI2 的双沿
 *   → 每圈脉冲数 = PPR × 4
 *
 * 计数方向由 A、B 相位差决定:
 *   A 超前 B 90° → 递增 (正转)
 *   B 超前 A 90° → 递减 (反转)
 *
 * 计数范围: 0 ~ Period(=65535), 自动回绕
 * 65535+1 → 0, 0-1 → 65535
 */
```

### 4.4 踩坑记录

| 问题 | 现象 | 原因 | 修复 |
|:-----|:-----|:-----|:-----|
| int16_t 溢出 | 角度从 2820° 跳到 -2520° | count>32767 时强转 int16_t 变负数 | 用 uint16_t, 只取 `% CPR` |
| PPR 设置错误 | 角度变化速度不对 | 设 400 实际编码器 1024 线 | 确认硬件手册 |
| 角度累积 | OLED 显示几千度 | 直接 count/CPR×2π 没取模 | `raw % ENCODER_CPR` 去整圈 |
| M 法测速回绕 | 高速时速度突变 | count 溢出时 delta 算错 | uint16_t 减法自动处理回绕 |

---

## 5. 阶段 3: 编码器闭环角度 (电子换相)

### 5.1 启动状态机 (main.c TIM3 中断)

```c
/*
 * 启动状态机 — 从开环到闭环的过渡
 *
 * 为什么不能直接用编码器角度起步?
 *   静止时编码器角度不动 → θ 不变 → 电压矢量不旋转
 *   → 转子被吸住不动 (给再大电压也一样)
 *
 * 为什么 BLDC 用霍尔能起步?
 *   六步换相的换相顺序是预设的:
 *   霍尔 60°→ 换相 → 转子转到 120°→ 换相 → ...
 *   有预设的旋转顺序, 不是完全等传感器触发
 *
 * 我们的方案:
 *   先用虚拟角度产生旋转磁场, 电机起步
 *   等编码器测到转速 > 0 后, 切到编码器角度
 *   这就是"电子换相" — 用编码器代替机械换向器
 */
```

### 5.2 状态切换流程

```text
mode 0: 正转扫频 (1000ms)
  θ = 270° → 每步 +0.00628rad → 630° (一圈)
  电压矢量旋转 → 转子被拖着起步
  │
mode 1: 反转扫频 (1000ms)
  θ 递减 → 回到 270°
  正反转消回差
  │
mode 2: 第一次对齐 (1200ms)
  前 700ms: 电压固定在 270° (A 相方向), 转子稳定
  后 500ms: 每 1ms 读一次编码器, 累积求平均
  结果 = offset_1
  │
mode 3: 再转一圈
  换到不同位置做第二次对齐
  │
mode 4: 第二次对齐 (1200ms)
  结果 = offset_2
  │
mode 5: 锁定
  final_offset = (offset_1 + offset_2) / 2
  θ = Encoder_GetElectricalAngle()
  电流环 PI 开始工作
```

### 5.3 电子换相原理

```text
有刷直流电机:
  碳刷 + 换向器 → 机械方式切换电流方向
  电流始终在 q 轴 → 持续产生转矩

无刷电机 + 编码器 (我们的方案):
  编码器读位置 → 软件算 θ → InvPark
  电压始终在 θ+90° (q 轴) → 持续产生转矩
  这就是"电子换向器"

区别:
  有刷: 机械换向 (有磨损)
  无刷: 电子换向 (无磨损, 但需要位置传感器)
```

### 5.4 踩坑记录

| 问题 | 理解 |
|:-----|:------|
| 有编码器就能直接起步? | ❌ 不能! 静止→角度不动→电压不动→不转 |
| 给 12V 够大了吧? | ❌ 再大也只是吸得更紧, 不是旋转 |
| BLDC 用霍尔为什么能起步? | ✅ 六步换相有**预设换相顺序**等着触发 |
| 虚拟角度是做什么的? | ✅ 强行创造旋转磁场, 等转子动起来再切编码器 |

---

## 6. 阶段 4: 电流采样

### 6.1 硬件链路

```text
相电流 I (A)
    ↓ 流过 10mΩ 采样电阻
电阻压降 V = I × 0.01 (V)
    ↓ INA240A2PWR 放大 50 倍
运放输出 Vout = Vref/2 + I × 0.01 × 50
              = 1.65V + I × 0.5V/A
    ↓ ADC1 采样 (12-bit, 0~3.3V)
ADC 值 = Vout / 3.3V × 4096
```

### 6.2 数值示例

```text
电流 0A:    Vout = 1.65V → ADC = 2048
电流 +1A:   Vout = 2.15V → ADC = 2669  (差 621)
电流 -1A:   Vout = 1.15V → ADC = 1427  (差 -621)
电流 +3.1A: Vout = 3.20V → ADC = 3972  (满量程)
电流 -3.1A: Vout = 0.10V → ADC = 124   (满量程)

LSB_TO_AMPS = 3.3V / 4096 / 0.01Ω / 50
            = 0.00161 A/LSB
```

### 6.3 完整代码 (current.c)

```c
/*
 * 电流采样 — ADC 注入组 + 软件触发
 *
 * 为什么用注入组 (Injected Group)?
 *   CubeMX 把常规组配成 TIM8 TRGO 硬件触发
 *   我们不碰它, 额外开注入组软件触发
 *   注入组有自己的数据寄存器 JDR1/JDR2
 *   和常规组互不干扰
 *
 * ADC_JSQR 寄存器 (地址 0x04):
 *   JL[1:0]  bit 20:19  序列长度 (01=2 次转换)
 *   JSQ1[4:0] bit 4:0    第1个通道号
 *   JSQ2[4:0] bit 9:5    第2个通道号
 *
 * ADC_CR2 相关位:
 *   ADON    bit 0:  ADC 上电
 *   JSWSTART bit 22: 启动注入组转换
 *
 * ADC_SR 相关位:
 *   JEOC    bit 4:  注入组转换完成标志
 *
 * ADC_JDR1/2  (地址 0x3C/0x40): 注入组数据寄存器
 */
```

### 6.4 校准 (零点偏移)

```c
void Current_Calibrate(void)
{
    /*
     * 电机静止时, 电流为 0
     * INA240 输出 Vref/2 ≈ 1.65V
     * 但每块板子有微小差异 (1.4V~1.7V)
     * 读 50 次取平均作为零位偏移
     *
     * 后来: Ia: 50次读数的和 / 50
     * 运行时: I = (ADC_raw - offset) × LSB_TO_AMPS
     */
    for (int i = 0; i < 50; i++) {
        ADC1->CR2 |= ADC_CR2_JSWSTART;
        while (!(ADC1->SR & ADC_SR_JEOC));  // 等转换
        sum_a += ADC1->JDR1;
        sum_b += ADC1->JDR2;
        HAL_Delay(2);
    }
    offset_raw_a = sum_a / 50;
    offset_raw_b = sum_b / 50;
}
```

### 6.5 实时读取

```c
PhaseCurrent Current_GetPhaseCurrents(void)
{
    // 软件触发注入转换
    ADC1->CR2 |= ADC_CR2_JSWSTART;

    // 等 JEOC (带超时防死锁)
    uint32_t timeout = 10000;
    while (!(ADC1->SR & ADC_SR_JEOC)) {
        if (--timeout == 0) break;
    }

    // 读结果
    uint16_t ra = ADC1->JDR1;   // CH4 = A 相
    uint16_t rb = ADC1->JDR2;   // CH5 = B 相

    // 转电流 (减去偏移)
    cur.a = (float)((int16_t)ra - offset_a) * LSB_TO_AMPS;
    cur.b = (float)((int16_t)rb - offset_b) * LSB_TO_AMPS;
    cur.c = -(cur.a + cur.b);   // 基尔霍夫: Ia+Ib+Ic=0
}
```

### 6.6 踩坑记录

| 问题 | 现象 | 原因 | 修复 |
|:-----|:-----|:-----|:-----|
| 扫描模式双通道 | 只读到 Ib, Ia=0 | DR 只存最后一个结果 | 禁用扫描, 每步一个通道 |
| while(EOC) 死循环 | 卡死在校准 | ADC 配置不对, EOC 不置位 | 加 timeout, 改用注入组 |
| ADON=0 | 电流一直为 0 | HAL_ADC_Init 不设 ADON | `ADC1->CR2 |= ADC_CR2_ADON` |
| DMA 配置困难 | ADC_Start_DMA 报错 | 需要完整 DMA 句柄和中断 | 弃用 DMA, 改用注入组 |
| HAL_ADC_Init 清配置 | 通道配了等于没配 | 重复 Init 把 SQR 清空了 | Init 后重新 ConfigChannel |

---

## 7. 阶段 5: Clark + Park 变换

### 7.1 为什么要变换

```text
电机三相电流 Ia, Ib, Ic 是正弦波, 频率随转速变
无法直接用 PI 控制正弦波 (PI 只能控直流量)

     Ia ~ sin(θ)       ← 随时间变
     Ib ~ sin(θ+120°)  ← 随时间变
     Ic ~ sin(θ-120°)  ← 随时间变

Clark 变换:  简化 3 个量 → 2 个正交量
     Iα = Ia
     Iβ = (Ia+2Ib)/√3

Park 变换:  用 θ 旋转, 把交流变直流
     Id =  Iα·cosθ + Iβ·sinθ
     Iq = -Iα·sinθ + Iβ·cosθ

结果: Id, Iq 是直流量, 可以用 PI 了!
      Id = 励磁分量 (控磁通, 永磁电机=0)
      Iq = 转矩分量 (控转矩, 这就是油门)
```

### 7.2 公式推导

#### Clark 变换推导

```text
三相空间矢量:
  Is =  Ia + Ib·e^(j120°) + Ic·e^(-j120°)
     = (Ia - Ib/2 - Ic/2) + j·(√3/2·Ib - √3/2·Ic)

代入 Ic = -(Ia+Ib) (基尔霍夫):
  Is = (Ia + Ib/2 + Ia/2) + j·(√3/2·Ib + √3/2·Ia + √3/2·Ib)
     = (3/2·Ia) + j·(√3/2·Ia + √3·Ib)

等幅值变换 (去掉 3/2 系数):
  Iα = Ia
  Iβ = (Ia + 2·Ib) / √3
```

#### Park 变换推导

```text
由 dq 到 αβ 的旋转矩阵:
  [Vα]   =  [cosθ  -sinθ] [Vd]
  [Vβ]      [sinθ   cosθ] [Vq]

反 Park 是这个矩阵 (dq→αβ)
Park  是这个矩阵的逆矩阵 (αβ→dq)
由于旋转矩阵是正交矩阵, 逆 = 转置:

  [Id]   =  [cosθ   sinθ] [Iα]
  [Iq]      [-sinθ  cosθ] [Iβ]

即:
  Id =  Iα·cosθ + Iβ·sinθ
  Iq = -Iα·sinθ + Iβ·cosθ
```

### 7.3 完整代码

```c
// Clark: ABC → αβ
AlphaBeta Clark(float ia, float ib)
{
    AlphaBeta ab;
    ab.alpha = ia;
    ab.beta  = (ia + 2.0f * ib) * 0.57735027f;  // 1/√3 ≈ 0.57735
    return ab;
}

// Park: αβ → dq
DQ Park(AlphaBeta ab, float theta)
{
    DQ dq;
    float c = cosf(theta);
    float s = sinf(theta);
    dq.d =  ab.alpha * c + ab.beta * s;
    dq.q = -ab.alpha * s + ab.beta * c;
    return dq;
}
```

### 7.4 物理意义速查

| 量 | 名称 | 坐标系 | 物理含义 |
|:---|:-----|:-------|:---------|
| Ia, Ib, Ic | 三相电流 | ABC 静止 | 硬件直接采到的 |
| Iα, Iβ | 两相电流 | αβ 静止 | Clark 后的正交量 |
| Id | d 轴电流 | dq 旋转 | 励磁分量, 和磁场同向 |
| Iq | q 轴电流 | dq 旋转 | **转矩分量**, 这就是油门 |

---

## 8. 阶段 6: 电流环 PI 控制

### 8.1 PI 控制器原理

```c
/*
 * PI 公式: V = Kp × error + Ki × ∫error dt
 *
 * 比例项 Kp:
 *   error 大 → V 大 → 快速响应
 *   Kp 太大 → 震荡
 *
 * 积分项 Ki:
 *   累积误差 → 消除静差
 *   只要误差还在, 积分就一直增加
 *   Ki 太大 → 超调, 饱和
 *
 * 限幅 (抗饱和):
 *   输出不能超过物理极限 (V_BUS)
 *   饱和时撤销本次积分, 防止积分越来越深
 *   这叫 anti-windup
 */
```

### 8.2 完整 PI 代码

```c
// PV 段定义
volatile float iq_target = 0.3f;         // Iq 目标电流 (A)
static float integral_d = 0, integral_q = 0;
static uint8_t pi_ready = 0;
#define PI_KP  0.3f                      // 比例系数
#define PI_KI  0.1f                      // 积分系数
#define PI_LIM 6.0f                      // 输出电压限幅

// TIM3 中断中 (LOCK 模式)
if (foc_mode == 5)
{
    // 首次进入: 初始化积分器 (保持 Vq 连续)
    if (!pi_ready) {
        integral_d = 0;
        integral_q = 1.5f / PI_KI;      // 匹配之前的开环 Vq=1.5V
        pi_ready = 1;
    }

    // 读当前 Id/Iq
    PhaseCurrent cur = Current_GetLast();
    AlphaBeta iab = Clark(cur.a, cur.b);
    DQ idq = Park(iab, angle);

    // Id 环 (目标 = 0)
    float err_d = 0.0f - idq.d;
    integral_d += err_d * 0.001f;
    float vd = err_d * PI_KP + integral_d * PI_KI;

    // Iq 环 (目标 = iq_target)
    float err_q = iq_target - idq.q;
    integral_q += err_q * 0.001f;
    float vq = err_q * PI_KP + integral_q * PI_KI;

    // 限幅 + 抗饱和 (anti-windup)
    if (vd > PI_LIM)  { vd = PI_LIM;  integral_d -= err_d * 0.001f; }
    if (vd < -PI_LIM) { vd = -PI_LIM; integral_d -= err_d * 0.001f; }
    if (vq > PI_LIM)  { vq = PI_LIM;  integral_q -= err_q * 0.001f; }
    if (vq < -PI_LIM) { vq = -PI_LIM; integral_q -= err_q * 0.001f; }

    v_dq.d = vd;
    v_dq.q = vq;
}
```

### 8.3 调参过程记录

```text
第 1 次: Kp=5, Ki=20
  → Vd/Vq 瞬间推到 12V 饱和
  → 转子被锁死, 电流很大, 严重发热
  → 原因: 增益太大, 积分饱和

第 2 次: Kp=0.8, Ki=0.3
  → 能转了, 但 Id/Iq 波动 ±0.5A
  → 轻微发热
  → 原因: 角度误差导致 Id/Iq 串扰

第 3 次: Kp=0.3, Ki=0.1, PI_LIM=6V
  → 不发热了
  → 但 Id/Iq 仍然不准确
  → 根本原因: 编码器对齐精度不够
```

### 8.4 失败根因分析

```text
编码器对齐误差 1° 机械
    ↓ × 7 对极
电角度误差 7°
    ↓
Park 用错误的 θ → Id 算出来 ≠ 真实 Id
    ↓
PI 看到 Id ≠ 0 → 调 Vd 试图拉回 0
    ↓
Vd 加了错的方向 → 电流增加但不产生转矩
    ↓
发热!
```

### 8.5 解决方案

| 方案 | 复杂度 | 效果 |
|:-----|:-------|:-----|
| 更好的对齐 (HFI) | 高 | 精度 <0.1° 电角度 |
| I/F 启动 + 电流环 | 中 | 不需要完美对齐 |
| 手动调偏移 (试错) | 低 | 试不同偏移值看 Id 最平稳的 |
| 放弃电流环, 用电压模式 | 低 | 不能精确控转矩 |

---

## 9. 参数推导过程

### 9.1 PWM 频率

```text
TIM8 配置: Prescaler=0, Period=399, Center-aligned

APB2_TIM = 168MHz (APB2 prescaler=2, 所以 timer=2×84=168MHz)
PWM 频率 = 168MHz / (399+1) / 2 = 210kHz

为什么是 210kHz?
  1) 高于人耳听觉范围 (>20kHz), 无噪音
  2) 逆变器开关损耗可接受
  3) ADC 采样窗口足够

中心对齐模式:
  计数器 0→399→0 为一个 PWM 周期
  输出电平在 CCR 处翻转
  50% 占空比 → CCR = 199.5 → 取整 199
```

### 9.2 FOC 控制频率

```text
TIM3 配置: Prescaler=83, Period=999

APB1_TIM = 84MHz (APB1 prescaler=4, timer=2×42=84MHz)
TIM3 频率 = 84MHz / (83+1) / (999+1) = 1kHz

为什么是 1kHz?
  1) PWM 频率 210kHz 的整数分之一, 同步性好
  2) 电流环带宽通常 ≤ 1/10 PWM = 21kHz, 1kHz 够用
  3) 1ms 内做完: 电流采样(~3µs) + PI(~5µs) + SVPWM(~2µs)
     总耗时 ≈ 10µs, 只占 1% CPU
```

### 9.3 电流采样参数

```text
ADC 时钟 = APB2/4 = 84MHz/4 = 21MHz
采样时间 = 28 周期
每通道转换时间 = 28/21MHz = 1.33µs
两通道 = 2.67µs

量程:
  3.3V / 2 / (0.01Ω × 50) = ±3.3A
  分辨率 = 3.3A / 2048 (半量程) ≈ 1.6mA/LSB

LSB_TO_AMPS 详细推导:
  Vref = 3.3V
  ADC 分辨率 = 12-bit = 4096 级
  每 LSB = 3.3V / 4096 = 0.806mV
  1A 电流 → Vout变化 = 1A × 0.01Ω × 50 = 0.5V
  ADC 变化 = 0.5V / 0.806mV = 620.6 LSB
  所以 1 LSB = 1/620.6 = 0.00161A
```

### 9.4 INA240A2PWR 输出范围

```text
供电: 3.3V (同 ADC Vref)
输出范围: 0.1V ~ 3.2V (轨到轨稍有裕量)
零电流输出: Vref/2 = 1.65V

正满量程: 3.2V - 1.65V = 1.55V → 1.55/0.5 = 3.1A
负满量程: 1.65V - 0.1V = 1.55V → -3.1A

ADC 范围对应:
  3.1A  → Vout = 3.2V  → ADC = 3972
  0A    → Vout = 1.65V → ADC ≈ 2048
  -3.1A → Vout = 0.1V  → ADC = 124
```

---

## 10. 公式推导

### 10.1 反 Park 变换 (dq→αβ)

```text
dq 坐标系以角速度 ω 旋转, 与转子同步
αβ 坐标系静止, 与定子对齐

从 dq 到 αβ 的变换是旋转:
  Vα = Vd·cosθ - Vq·sinθ
  Vβ = Vd·sinθ + Vq·cosθ

矩阵形式:
  [Vα]   =   [cosθ  -sinθ] [Vd]
  [Vβ]       [sinθ   cosθ] [Vq]

旋转矩阵 R(θ) 的性质:
  R·R^T = I (正交矩阵)
  R^-1 = R^T (逆=转置)

所以 Park 就是 R^T:
  [Id]   =  [cosθ   sinθ] [Iα]
  [Iq]      [-sinθ  cosθ] [Iβ]
```

### 10.2 Clark 变换 (ABC→αβ)

```text
三相 ABC 相差 120°
用欧拉公式表示旋转矢量:
  Is = 2/3·[Ia + Ib·e^(j·120°) + Ic·e^(-j·120°)]

展开实部 (α) 和虚部 (β):
  Iα = Ia
  Iβ = (Ia + 2×Ib) / √3

验证 Ia+Ib+Ic=0:
  Iβ = (Ia + 2Ib)/√3
     = (Ia - 2Ia - 2Ic)/√3  (代入 Ib = -Ia-Ic)
     = (-Ia - 2Ic)/√3
     = (Ia - Ic)/√3          (等价形式)
```

### 10.3 SVPWM (扇区判断版)

```text
标准 SVPWM 步骤:
1. 计算电压矢量幅值和角度
   Uout = √(Vd²+Vq²) / V_BUS
   angle = atan2(Vq, Vd)

2. 确定扇区 (6 个, 每 60° 一个)
   sector = floor(angle / 60°) + 1

3. 计算相邻矢量的作用时间 T1, T2
   T1 = √3 · sin(60°×sector - angle) · Uout
   T2 = √3 · sin(angle - (sector-1)×60°) · Uout
   T0 = 1 - T1 - T2  (零矢量)

4. 七段式调制 (中心对称, 最小开关次数)
   根据扇区分配 Ta, Tb, Tc
   写入 CCR 寄存器

简化版 (本项目):
  不用扇区判断, 直接用反 Clark:
  Va = Vα
  Vb = -½·Vα + (√3/2)·Vβ
  Vc = -½·Vα - (√3/2)·Vβ
  效果等价, 省去扇区判断的开销
```

---

## 11. 串口数据分析与调试

### 11.1 输出格式 (每 1 秒)

```text
Id, Iq, 编码器计数值
0.01,-0.37,16116
```

### 11.2 典型数据分析

```text
// 空载运行 (正常)
Id    Iq    编码器
0.01  0.22  30922   ← Id≈0, Iq≈0.22A (小转矩)
0.02  0.19  33964
0.00  0.24  37054

// Id/Iq 串扰 (编码器偏移不准)
Id    Iq    编码器
0.48 -0.09  15999   ← Id 波动大
-0.49 0.17  23310   ← 对极×7 放大了角度误差
0.10  0.69  26956
-0.44 0.76  45038

// 堵转 (抓住电机轴)
Id    Iq    编码器
0.90  0.81  5643     ← Iq 大增, Id 也偏
2.95 -0.44  15732   ← Id 失控, 角度误差放大
-2.50 1.00  30001   ← 发热!

// 1 秒平均后 (抵消正弦波动)
Id    Iq    编码器
0.00  0.00  55941   ← 正弦波动被平均抵消
0.00  0.00  34696   ← 但说明瞬间值确实在跳
```

### 11.3 调参时观察什么

```text
1. 空载时:
   Id → 应该接近 0 (±0.05A)
   Iq → 应该稳定在目标值附近

2. 加载时 (抓住轴):
   Iq → 应该上升 (PI 加大 Vq 维持目标电流)
   Id → 应该保持接近 0

3. 对齐好不好看两点:
   空载时 Id 最接近 0 → 对齐准
   加载时 Id 变化小 → 对齐准
```

---

## 12. 面试题与答案

### 12.1 基础题

**Q: FOC 是什么? 为什么要用 FOC?**

A: FOC (Field-Oriented Control, 磁场定向控制) 也叫矢量控制。它通过坐标变换, 把三相交流电机的控制变得像直流电机一样简单。直流电机只需要调一个电压就能控制转矩, 而 BLDC 有三相正弦电流。FOC 用 Clark+Park 把它们变成直流量 Id(励磁)和 Iq(转矩), 就可以用 PI 分别控制了。优点是效率高、转矩平稳、动态响应快。

---

**Q: 解释三种坐标系和为什么需要它们?**

A:
- **ABC (三相静止)**: 电机硬件直接连接的三个绕组, 互差 120°. 没法直接控, 三个量耦合的.
- **αβ (两相静止)**: 把三个量简化为两个正交量, 纯数学变换, 不算 α 轴就是 A 相方向.
- **dq (两相旋转)**: 和转子同步旋转, 量变成直流! d 轴对齐转子磁场, q 轴超前 90°. Id 控磁通, Iq 控转矩, 完全解耦.

核心逻辑: ABC(复杂三相) → αβ(简化两相) → dq(变直流, 好控制)

---

**Q: Id 为什么要控制为 0?**

A: 对于永磁同步电机 (PMSM/BLDC), 转子磁场由永磁体提供, 定子不需要额外的励磁电流。Id≠0 会产生额外的磁场, 要么和永磁体磁场叠加 (饱和), 要么抵消 (弱磁, 高速时才需要)。正常运行时 Id=0 效率最高, 任何不为 0 的 Id 都只会增加铜耗不产生转矩。

但有两个例外:
1. **弱磁控制 (Flux Weakening)**: 高速时让 Id < 0 抵消部分永磁磁场, 提高最高转速
2. **MTPA (最大转矩电流比)**: 对某些内嵌式永磁电机 (IPMSM), 利用磁阻转矩让 Id < 0 可以在同样电流下得到更大转矩

---

**Q: 为什么有编码器了还需要虚拟角度启动?**

A: 这个问题一开始我也理解错了。我原以为有编码器就能直接给 Vq 起步 (像 BLDC 用霍尔一样), 但实际上不行。原因:

静止时编码器角度不动 → 我们用的 θ 不变 → InvPark 产生的电压矢量固定 → 转子只会被吸到一个位置, 不会持续旋转。给 12V 也一样, 只是吸得更紧。

需要虚拟角度扫频先创造**旋转磁场**拖转子起步。这就像推车: 虚拟角度是手推车起步, 编码器是眼睛, 等车动起来眼睛才能看到位置变化, 手才能跟着推。

BLDC 霍尔能起步是因为六步换相的换相顺序是预设的, 到了霍尔角度就自动换, 不是等传感器触发的。

---

### 12.2 进阶题

**Q: 电流环 PI 调参经验?**

A:
1. 先 Kp 后 Ki: 先设 Ki=0, 调 Kp 让系统响应快但不震荡
2. 加 Ki 消除静差: 从 Ki=Kp/10 开始试
3. 观察单位阶跃响应: 不超调、不震荡、稳态误差小
4. 抗饱和 (anti-windup): 输出限幅时撤销本次积分, 防止积分越积越深

我实际调试中遇到的问题: Kp=5 太大, 输出瞬间推到 12V 饱和, 转子锁死发热。降到 Kp=0.3 才稳定。

电流环不稳定首先要怀疑的是**角度精度**, 不是 PI 参数本身。如果编码器零位偏移不准, Park 算出来的 Id/Iq 是串扰的, 再好的 PI 也调不好。

---

**Q: 编码器对齐不准会有什么后果?**

A: 这是这个项目遇到的最大坑。编码器装在轴上, 它的 0° 不一定等于电机磁铁的 N 极方向。需要做一个对齐校准。

如果偏移偏了 Δ 度:
```
误差 Δ° 机械 × 极对数 7 = 7Δ° 电角度
```

7° 电角度误差 → Park 算出来的 Id 里混进了 Iq 的分量, PI 看到 Id≠0 就调 Vd 想拉回 0, 结果 Vd 加在了错误的方向上 → 电流增加但不产生转矩 → 发热。

症状: 空载时 Id/Iq 有正弦波动 (±0.5A), 加载时波动更大。用 1 秒平均能抵消波动看平均值, 但瞬时值一直在跳。

---

**Q: 启动方式有哪几种?**

A:
1. **V/f 开环扫频 (本项目)**: 电压从低频慢慢升, 角度自己加, 磁场拖着转子起步。简单, 但带载能力差, 可能失步.

2. **I/F 控制 (工业常用)**: 电流环闭环 (I), 频率开环扫频 (F)。给固定 Iq 电流, 频率从 0 慢慢升。比 V/f 稳, 能带载。切闭环时需要平滑过渡.

3. **高频注入 (HFI, 高端伺服)**: 往 d 轴注入 1kHz 左右高频电压, 从电流响应里解算出转子精确位置 (利用 Ld≠Lq 的磁凸极效应)。零速就能知道位置, 不需要扫频。对齐精度 <0.1° 电角度.

4. **六步换相起步切 FOC**: 先当普通 BLDC 用六步换相起步, 跑顺了切 FOC。低成本方案.

---

**Q: SVPWM 和 SPWM 有什么区别?**

A:
1. **母线利用率**: SPWM 最大相电压 = V_BUS/2, SVPWM = V_BUS/√3 ≈ 0.577·V_BUS, 高了约 15%.
2. **谐波**: SVPWM 的谐波更小, 电流纹波低.
3. **实现**: SPWM 直接和三角波比较, SVPWM 需要扇区判断和矢量合成.
4. 本项目用的简化版 (反 Clark + 归一化) 效果和 SVPWM 等价, 但省去了扇区判断.

---

**Q: 你怎么调试这个项目的?**

A: 主要靠串口看数据:
1. 空载时看 Id 是否≈0 — 判断对齐精度
2. 加载时看 Iq 是否响应 — 判断电流环是否工作
3. 1 秒平均值看稳态, 100ms 原始值看瞬时波动
4. 示波器看 PWM 波形和电流波形 (如果有条件)
5. OLED 显示实时值方便现场看

也踩了很多坑: int16_t溢出导致角度乱跳、ADC没上电读到0、while(EOC)死循环、PI增益太大锁死转子、DMA配置太复杂改用注入组...

---

## 13. 后续深入学习方向

### 13.1 高频注入 (HFI)

```
向 d 轴注入高频电压 (~1kHz)
测量电流响应 → 从 Ld≠Lq 解算转子位置
零速就能精确定位 → 不需要扫频对齐
```

### 13.2 I/F 控制

```
电流环闭环, 频率开环扫频
启动平滑, 带载能力强
需要在适当时候切到闭环 FOC (平滑过渡)
```

### 13.3 MTPA (最大转矩电流比)

```text
对 IPMSM (内嵌式永磁电机):
  Ld < Lq → 磁阻转矩可用
  Id < 0 在某些条件下可提高转矩/电流比
  需要查表或在线搜索最优 Id
```

### 13.4 弱磁控制 (Flux Weakening)

```text
超过额定转速后:
  母线电压不够产生足够的反电动势
  让 Id < 0 抵消部分永磁磁场
  降低反电动势, 提高转速
```

### 13.5 无传感器 FOC (Sensorless)

```text
不用编码器, 靠电流反电动势估算转子位置
  • 滑模观测器 (SMO): 简单, 低速差
  • 龙贝格观测器: 精度更高
  • 模型参考自适应 (MRAS): 对参数敏感
```

---

## 附录: 项目文件结构

```text
D:\Desktop\SimpleFOC\
├── CMakeLists.txt                 # CMake 构建文件
├── SimpleFOC.ioc                  # CubeMX 工程
├── startup_stm32f407xx.s          # 启动文件
├── STM32F407XX_FLASH.ld           # 链接脚本
├── Core/
│   ├── Inc/
│   │   ├── foc.h                  # FOC 函数声明
│   │   ├── encoder.h              # 编码器 API
│   │   ├── current.h              # 电流采样 API
│   │   ├── main.h                 # 主头文件 (引脚定义)
│   │   ├── tim.h / adc.h / ...    # CubeMX 生成
│   └── Src/
│       ├── main.c                 # ~470 行 (主逻辑)
│       ├── foc.c                  # ~120 行 (FOC 算法)
│       ├── encoder.c              # ~200 行 (编码器驱动)
│       ├── current.c              # ~100 行 (电流采样)
│       ├── tim.c / adc.c / ...    # CubeMX 生成
├── Drivers/
│   ├── UserDrivers/
│   │   ├── OLED.c / OLED.h        # 江协科技 OLED 驱动
│   │   ├── OLED_Data.c / .h      # 字库
│   ├── STM32F4xx_HAL_Driver/     # HAL 库
│   └── CMSIS/                    # CMSIS 核心
├── SimpleFOC/                    # 参考: SimpleFOC 完整移植
│   ├── SimpleFOC/
│   │   ├── BLDCMotor.c/h         # FOC 电机控制
│   │   ├── pid.c/h               # PID 控制器
│   │   ├── foc_utils.c/h         # 数学工具
│   │   ├── MagneticSensor.c/h    # 磁编码器
│   │   └── ...
│   └── Core/Src/main.c           # 参考: 完整 FOC 实现
└── FOC学习总结.md                 # 本文件
```
