# 智能小车（椰椰杯巡线车）

> **第一次接触这块板子？先看 [docs/00-先看这个.md](docs/00-先看这个.md)。**
> 那一篇是写给零基础的：不用 CubeMX，五步让两块板的 LED 按正确次数闪起来。

一个**能直接编译、能直接跑**的巡线小车项目：**两块 STM32F103 + 一块 OpenMV**，
麦轮底盘，按「2026 椰椰杯」赛道（50cm 宽黑边、含约 77° 急弯）设计。

## 为什么要两块板

一辆麦轮车要四个电机，一块 Blue Pill 只够凑合；更重要的是**布线**：
车头两块电机、车尾两块电机，中间隔着整个底盘。两块板各自就近驱动，
电机线短、干扰小，坏一块换一块也不用拆整车。

```
                    ┌─────────────┐
   OpenMV ─────────►│ 前桥 master  │──┐  USART3 → 后桥
   视觉帧 25Hz       │ 两个轮子     │  │  链路帧 50Hz
                    └─────────────┘  │
                    ┌─────────────┐  │
                    │ 后桥 slave   │◄─┘
                    │ 两个轮子      │
                    └─────────────┘
```

**两块板的代码完全相同**，靠两个编译宏区分（`CAR_AXLE` / `CAR_IS_MASTER`），
`make` 一次出两个 hex。烧反了不会炸，但车会走得很怪——开机 LED
闪 3 下是前桥、闪 2 下是后桥，装车前看一眼。

## 目录结构

```
IntelligentVehicle/
├── firmware/     STM32F103C8T6 固件（裸机、寄存器级、无 HAL 依赖）
│   ├── inc/ src/   两块板共用的 10 个模块
│   ├── Makefile    make → build/front/car_front.hex + build/rear/car_rear.hex
│   └── STM32F103C8Tx_FLASH.ld
├── vision/       OpenMV 视觉（MicroPython）：找线 + 转角状态机
├── tools/        PC 端工具：假数据发生器（三种帧都能发）、串口监视器、键盘遥控
├── tests/        单元测试（C 一份 + Python 两份）
└── docs/         架构、协议、接线、调参、上电调试、联调
```

## 现在就能验证的三件事

```bash
# 1. 固件能编译（需要 arm-none-eabi-gcc）
cd firmware && make
#    → build/front/car_front.hex   FLASH 12.0%  RAM 11.3%
#    → build/rear/car_rear.hex     FLASH 10.8%  RAM 11.2%

#    只编一块：
#    make front          /  make rear

# 2. 协议对得上（C 和 Python 用同一组测试向量）
cd firmware && make test             # 249 checks, 0 failed
python tests/test_protocol.py        # 20 tests OK
python tests/test_state_machine.py   # 12 tests OK

# 3. 没有硬件也能把链路跑起来
python tools/fake_sender.py --stdout --frames 10
python tools/fake_sender.py --out out/lap.bin --scenario lap
python tools/monitor.py --file out/lap.bin

#    只测后桥（假装自己是前桥，发链路帧）：
python tools/fake_sender.py --port COM6 --mode link --scenario turn

#    用键盘开车（前桥接 USB-TTL，W/A/S/D/Q/E，空格停）：
python tools/teleop.py --port COM5
python tools/fake_sender.py --port COM5 --mode teleop --scenario walk
```

第 3 步很关键：**后桥还没跟前桥连上就能单独测**，
OpenMV 到货之前前桥也能用假数据调。

## 数据怎么流动

```
  摄像头              OpenMV            前桥 STM32                后桥 STM32
 ┌──────┐   ┌──────────────────┐   ┌────────────────────┐   ┌──────────────┐
 │ 灰度 │──►│ 三带找黑块→加权   │   │ USART2 收 6 字节    │   │ USART2 收 8 字节│
 └──────┘   │    ↓             │   │   ↓                │   │   ↓          │
            │ 偏角/斜率/丢线    │   │ 200ms 没帧 → 停车   │   │ 60ms 没帧→停车│
            │    ↓             │   │   ↓                │   │   ↓          │
            │ 转角状态机        │   │ vx,ω → 麦轮逆解     │   │ 左/右轮目标   │
            │    ↓             │   │   ├─ 前两轮 → PID   │   │   ↓          │
            │ 6 字节帧 25Hz ───┼──►│   └─ 后两轮 → USART3┼──►│ 2×PID        │
            └──────────────────┘   │ 2×20kHz PWM        │   │ 2×20kHz PWM  │
                                   └────────────────────┘   └──────────────┘
```

一句话：**OpenMV 只负责「看清」，前桥负责「判断」和「前两个轮子」，
后桥只负责「后两个轮子」**。三段之间只有两条约定：6 字节视觉帧、8 字节链路帧
（见 [docs/02-protocol.md](docs/02-protocol.md)）。

## 硬件清单

| 件 | 型号 | 数量 | 备注 |
|---|---|---|---|
| 主控 | STM32F103C8T6（Blue Pill） | **2** | 72MHz，64KB Flash / 20KB RAM |
| 视觉 | OpenMV（H7 / H7 Plus） | 1 | 只跑灰度 QQVGA |
| 电机 | JGA25-370 带霍尔编码器，减速比 1:30 | 4 | 麦轮 |
| 驱动 | TB6612FNG 模块 | **2** | 每块板一片 |
| 电源 | 3S 锂电 11.1V + LM2596 降压（≥3A） | 1 | 5V 给两块板和 OpenMV |
| 调试 | USB-TTL（CH340/CP2102） | **2** | 两块板各一个，能同时看 |
| 下载器 | ST-Link V2 | 1 | 两块板轮流烧 |

## 接线一句话版

每块板都长这样（两板完全相同）：

| STM32 | 接到 |
|---|---|
| PA8 / PA9 | TB6612 的 PWMA / PWMB（左右轮） |
| PB12~PB15 | TB6612 的 AIN1/AIN2/BIN1/BIN2（左右轮方向） |
| PB2 | TB6612 的 STBY |
| PA0/PA1、PA6/PA7 | 左右编码器的 A/B |
| PA2/PA3 | **前桥**：OpenMV 的 P5/P4；**后桥**：前桥的 PB10 |
| PB6/PB7 | 调试串口（USART1 重映射，注意不是 PA9/PA10） |
| PB10 | **前桥专用**：接到后桥的 PA3 |
| PC13 | 板载 LED |

板间只有 3 根线：`前桥 PB10 → 后桥 PA3`、`GND—GND`、可选 5V。

**一定要共地**，三块板（含 OpenMV）不共地会收到一堆乱码帧。
完整表格和电源接法见 [docs/03-wiring.md](docs/03-wiring.md)。

## 文档

| 文件 | 内容 |
|---|---|
| [docs/00-先看这个.md](docs/00-先看这个.md) | **纯新手从这里开始**：要买什么、烧两块板的顺序、报错怎么办 |
| [docs/01-architecture.md](docs/01-architecture.md) | 模块划分、每个文件管什么、为什么这么分 |
| [docs/02-protocol.md](docs/02-protocol.md) | 三种帧、状态位、时序、测试向量、为什么发轮速 |
| [docs/03-wiring.md](docs/03-wiring.md) | 完整引脚表、板间连线、电源与共地、四个坑 |
| [docs/04-tuning.md](docs/04-tuning.md) | PID 怎么整定、阈值怎么标、状态机 N/M 怎么调 |
| [docs/05-bringup.md](docs/05-bringup.md) | 从焊电源到跑全图的验收阶段 |
| [docs/06-integration.md](docs/06-integration.md) | 接手别人的控制代码怎么合并（历史文档，已被双板架构取代） |
| [docs/07-teleop.md](docs/07-teleop.md) | **用键盘让车前后左右走**：接线、烧板、按键表、不对怎么办 |

## 这份代码的边界（先看清楚再动手）

已经做完并验证过的：

- 两块板的固件都能编译（零警告），协议解析的 **230 项断言**全过；
- 状态机 12 项断言全过（急弯识别、出弯、丢线保持方向、整圈两个弯）；
- PC 端假数据发生器能发两种帧，监视器回放 25Hz、坏帧 0。

**没有**验证过的（因为手上没有硬件）：

- 真实摄像头的阈值、曝光、`ANGLE_GAIN` 标定 —— 必须现场调，见 [docs/04-tuning.md](docs/04-tuning.md)；
- 真实电机的 PID 参数 —— 现在是保守初值，装车要重调；
- **前后桥之间的时序**：60ms 超时是算出来的，没在真车上测过；
- 麦轮的实际打滑、四个轮子的安装方向 —— 大概率要把 `MOTOR_DIR_SIGN_x`
  或 `ENC_DIR_SIGN_x` 改成 `-1`，见 [docs/05-bringup.md](docs/05-bringup.md)。

所以第一次上车**一定低速**（先把 `SPEED_MAX_MM_S` 改成 150 试），
并且在车底下垫起来先看四个轮子转得对不对。
