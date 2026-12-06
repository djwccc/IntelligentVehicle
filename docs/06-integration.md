# 联调：怎么把「控制手的代码」和「仓库的代码」合成一个

> **⚠️ 状态：历史文档（v1 单板四轮架构）。**
>
> 项目已经改成**双板**（前桥 master + 后桥 slave，每板两轮），
> 架构见 [01-architecture.md](01-architecture.md)，接线见 [03-wiring.md](03-wiring.md)。
> 前桥的固件已经按双板重写并编译通过，本文档里「直接合并他的 Motor/Encoder/PID」
> 的建议**不要再照做**——他的代码是单板四轮的，引脚也和现在的双板方案不同。
>
> 本文档保留的价值只有两条：
> 1. 第二节的 6 条评审意见，是接手别人代码时的通用检查清单；
> 2. 第三节的验收思路（用假数据把「串口 → 目标速度」这一段单独跑通）依然成立。
>
> 现在的做法：**两块板都烧仓库的固件**，用 `make` 一次编出 `car_front.hex`
> 和 `car_rear.hex`。他那份 `main.c` 只当参考，不合并。

## 一、先说结论：以谁为准

现在有两个工程，各有各的长处：

| | 控制手的工程 | 仓库 `firmware/` |
|---|---|---|
| 硬件驱动 | **已在他的板子上跑通**（Motor/Encoder/PID 都有实物验证） | 寄存器级重写，没上过板 |
| 控制逻辑 | 只有「定速跑两个轮子」 | 4 轮麦轮逆解 + 超时 + 丢线兜底 |
| 通信协议 | 没有 | 已测 213 项断言 |

**合并原则：硬件层用他的，逻辑层用仓库的。**

- 保留：`Motor.c/.h`、`Encoder.c/.h`、`PID.c/.h`、`Delay.c`、他的串口驱动
  —— 这些已经踩过引脚和定时器的坑，重写一遍纯浪费；
- 替换：`main.c` 里的控制逻辑，换成仓库的 `protocol.c` + `control` 思路；
- 不要：直接把仓库整个 `firmware/` 塞给他，引脚对不上会怀疑人生。

理由：`protocol.c` 和状态机是**纯逻辑、零硬件依赖**（只 include `stdint.h`），
放进任何工程都能编。而引脚、定时器、电机方向这些东西只有实物能验证，
谁验证过就用谁的。

---

## 二、给控制手的评审意见

当前这版 `main.c` 有 6 个问题，按严重程度排：

### 1. 只有两个电机（架构级）

```c
Motor_SetPWM(1, pwm_L);  // B通道 -> 左后
Motor_SetPWM(2, pwm_R);  // A通道 -> 右后
```

底盘是**麦轮四驱**，不是前后两驱。变量名叫 `target_M2` / `target_M4`（暗示四个电机），
注释写「左后 / 右后」（暗示两驱），自相矛盾。

麦轮的四轮速度是四个**独立**量：

```
M1 = vx - vy - k·ω      0=左前
M2 = vx + vy + k·ω      1=右前
M3 = vx + vy - k·ω      2=左后
M4 = vx - vy + k·ω      3=右后      k = 半轴距 + 半轮距
```

只驱动两个轮子，车只会原地打转，不会沿黑线前进。

### 2. 目标速度写死

```c
int16_t target_M2 = 15;   // 写死
```

视觉帧进来以后，这个 15 必须被替换成「根据 angle 和 state 算出来的四轮目标」。
否则视觉调得再好，车也只会匀速直线冲出去。

### 3. `Delay_ms(10)` 会丢串口字节

```c
while(1) { ... Delay_ms(10); }
```

115200 波特率下，10ms 最多能来 **115 个字节**，而 USART 只有 1 个字节的接收寄存器。
现在没有串口所以看不出来，一接上视觉就会疯狂丢字节、校验错。

正确做法（三选一，从易到难）：

1. **接收中断 + 环形缓冲**（推荐）：`USART2_IRQHandler` 里把字节塞进 256 字节的环，
   主循环慢慢取；
2. 主循环不延时，用 `millis()` 判断 10ms 到了没（仓库 `main.c` 就是这么做的）；
3. DMA + 空闲中断（最好，但 F103 的 USART2 配起来麻烦）。

### 4. 没有超时保护

视觉断线、摄像头卡死、串口线松了 —— 车会保持最后的 PWM 继续冲。
仓库里 `control.c` 的规则是：**200ms 没收到合法帧 → 目标速度归零**。
这条必须加，不然第一次联调就可能撞墙。

### 5. 单位没对齐

`Encoder_Get()` 返回的是「每 10ms 的计数增量」还是「累计计数」？

- 如果是**累计值**，PID 会一直发散（误差永远是负的且越来越大）；
- 如果是**增量**，还要问清是原始计数还是 mm/s。

仓库里统一用 **mm/s**（`ENC_CNT_PER_REV = 11×4×30 = 1320`，轮径 65mm）。
两边单位不统一，联调第一天就会为了「为什么 PID 输出是 3000」吵一架。

### 6. PID 参数与量纲不匹配（待确认）

```c
PID_Init(&pid_L, 10.0, 0.5, 0.5);   // Kp=10
```

Kp=10 只有在「误差单位 = 计数，输出单位 = PWM 千分比」时才合理。
需要确认 `PID_Calc()` 里：

- 输出有没有限幅？（没有的话积分饱和，第一次跑就满速）
- 积分项有没有单独限幅？
- 返回值是 `int16_t`，但内部如果用 `float` 累加，饱和后要能退出来。

---

## 三、移植步骤（半天工作量）

### 第 1 步：把 `protocol.c` 加进他的工程

从仓库拷两个文件（纯 C，无依赖）：

```
firmware/inc/protocol.h
firmware/src/protocol.c
```

Keil 里 Add Existing Files 加进去即可。它只依赖 `<stdint.h>`。

### 第 2 步：改 `main.c`

```c
#include "stm32f10x.h"
#include "Delay.h"
#include "Motor.h"
#include "Encoder.h"
#include "PID.h"
#include "protocol.h"          /* ← 新增 */

PID_TypeDef pid_L, pid_R;
static proto_t link;

/* 目标速度的基准值（单位跟你的 PID 一致，先用 15 试） */
#define BASE_SPEED   15
/* 1 度偏角换来多少速度差，先给 0.2，跑起来再调 */
#define STEER_K      0.2f

int main(void)
{
    Motor_Init();
    Encoder_Init();
    PID_Init(&pid_L, 10.0, 0.5, 0.5);
    PID_Init(&pid_R, 10.0, 0.5, 0.5);
    proto_init(&link);
    Uart2_Init(115200);            /* ← 用你自己的串口驱动，接 PA2/PA3 */

    for (;;) {
        /* ---- 1. 收字节，喂给协议解析器 ---- */
        while (Uart2_GetByte(&c)) {
            proto_feed(&link, c, millis());
        }

        /* ---- 2. 每 10ms 算一次，不阻塞 ---- */
        if (millis() - last_ms < 10) continue;
        last_ms = millis();

        /* ---- 3. 从帧里取目标，超时就是 0 ---- */
        int16_t tgt_l = 0, tgt_r = 0;
        if (!proto_is_timed_out(&link, millis(), 200)) {
            float angle_deg = (float) link.angle * 0.1f;
            float diff = angle_deg * STEER_K;     /* 正角度 = 右转 */

            if (link.state & ST_LINE_LOST) {
                diff = (link.state & ST_DIR_MASK) == ST_DIR_RIGHT ? +8.0f : -8.0f;
            }
            tgt_l = (int16_t)(BASE_SPEED + diff);
            tgt_r = (int16_t)(BASE_SPEED - diff);
        }

        /* ---- 4. 闭环 ---- */
        Motor_SetPWM(1, PID_Calc(&pid_L, tgt_l, Encoder_Get(1)));
        Motor_SetPWM(2, PID_Calc(&pid_R, tgt_r, Encoder_Get(2)));
    }
}
```

注意这个示例**只驱动两个轮子**，是为了让他先验证「串口 → 目标速度」这段通了。
通了他再把四个轮的逆解补上（直接抄仓库 `control.c` 的 `mecanum_inverse`）。

### 第 3 步：先不发真视觉，用假数据验证

```bash
python tools/fake_sender.py --port COM5 --scenario straight
python tools/fake_sender.py --port COM5 --scenario turn
# 然后 Ctrl+C 停掉，看车会不会在 200ms 内停
```

---

## 四、联调验收清单

按顺序勾，任何一条不过就不要往下走：

- [ ] 串口能收到帧：`ok` 在涨，`bad` 一直是 0
- [ ] 发 `straight`：两个（以后是四个）轮子同向同速
- [ ] 发 `turn`：左右轮出现明显差速
- [ ] 停发帧（Ctrl+C）：**200ms 内轮子停转**
- [ ] 把 TX 线拔掉再插上：能自动恢复，不需要复位
- [ ] 发 `lost` 场景：车按上次方向盲转，900ms 后停

---

## 五、合并前必须问清的三件事

1. **引脚表**：他用了哪几个定时器出 PWM、哪两个 USART、编码器接哪个定时器？
   （如果 PWM 用 TIM1 的 PA9/PA10，就和 USART1 冲突，仓库就是因此改用 USART2 的）
2. **`Encoder_Get()` 的单位**：增量还是累计？原始计数还是换算过？
3. **`PID_Calc()` 的输出范围和限幅**：0~1000 还是 0~100？积分有没有限幅？

这三个问题不问清，联调时会出现「代码都对，车就是不动」这类最难查的问题。
