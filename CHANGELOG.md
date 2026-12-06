# 更新记录

本项目版本号写在 `VERSION` 文件里，每个版本对应一个 git 标签（`v0.1`、`v0.2`…）。
编译好的固件放在 GitHub 的 Releases 页面，不在仓库里（仓库只放源码）。

---

## v0.1 — 2026-12-06

首个可用版本：双板架构跑通，能收视觉帧、能按偏角差速、能转弯。

### 固件（firmware/）

- STM32F103C8T6 **双板**架构：前桥收视觉帧做决策，经 USART3 把两个后轮的目标占空比发给后桥，后桥照着执行
- 寄存器级裸机，不依赖 HAL / CMSIS / CubeMX，`make` 一次编出 `car_front.hex` 与 `car_rear.hex`
- 开环巡线控制，全部行为由 `control.c` 顶部 7 个数决定：
  - 直道 `SPEED_STRAIGHT = 300`
  - 偏角差速：`每 1° 差 2`，上限自动等于 `SPEED_STRAIGHT - SPEED_MIN_RUN`
  - 转弯 `500 / 250`，看到弯先直行 444ms 再打方向
- 协议三合一，靠帧头区分：
  - `AA 55` 二进制视觉帧（6 字节）
  - `<ang,off,flag>` 文本视觉帧（视觉A 的 OpenMV 用这个）
  - `AA 55` 链路帧（8 字节，前桥→后桥，50Hz）
- 单元测试 **269** 项：组帧、校验、断包重同步、超时、ASCII 帧、混流互不干扰

### 视觉（vision/、vision_omv/）

- `vision_omv/main.py`：OpenMV H7 + 固件 5.0 适配版
  - 双 ROI 回归拟合，四种弯道 flag（左/右锐角、左/右直角）
  - 50Hz 文本帧输出，`FLIP_180` 支持倒装
  - 兼容层：`theta()/xmid()/seg()` 同时支持「方法」与「属性」两种固件返回
- `vision/`：离线调试用的线路检测、状态机、协议实现（可在 PC 上跑）

### 工具（tools/）

- `fake_sender.py`：假数据发送，支持视觉帧 / 链路帧 / 文本帧三种模式与多种场景
- `monitor.py`：串口监视与回放
- `teleop.py`：键盘遥控（主固件当前已不解析遥控帧，保留备用）
- `make_sim_track.py` / `sim_check.py`：生成屏幕模拟赛道图，并离线预演视觉输出

### 教学（mycar/）

从零开始的 4 文件工程，第 1 课「点灯」，配 1~7 课路线图。
适合完全没碰过 STM32 的人先从「让灯闪」建立信心。

### 文档（docs/）

| 文件 | 内容 |
|---|---|
| 00-先看这个 | 新手入口：五步烧录、报错对照 |
| 01-architecture | 分层架构与数据流 |
| 02-protocol | 三种帧的字段、校验、时序 |
| 03-wiring | 双板接线表、电源、常见坑 |
| 04-tuning | 调参顺序 |
| 05-bringup | 分阶段调试 |
| 06-integration | 与控制手代码的对接（历史文档） |
| 07-teleop | 遥控模式 |
| 08-tuning-card | 参数速查卡 |

### 已知限制

- 开环控制：电池电压下降、地面摩擦变化都会影响实际速度，偏角修正幅度受电机死区限制（基准速度低于约 300 时差速能力很弱）
- 转弯是「看到弯 → 等 444ms → 固定差速」的开环策略，不闭环修正转角
- 视觉端阈值（`BLACK_THRESHOLD = (0,60)`）需要在比赛场地的灯光下标定
- 遥控帧（`AA 56`）目前未接回主固件

---

## 固件下载

见 GitHub Releases 页面：`car_front_v0.1.hex`（烧前桥）、`car_rear_v0.1.hex`（烧后桥）。

烧录命令（ST-Link）：

```powershell
STM32_Programmer_CLI.exe -c port=SWD mode=UR reset=HWrst -w car_front_v0.1.hex -v -rst
```

校验值见同目录的 `SHA256SUMS.txt`。
