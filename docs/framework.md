# Helios Framework —— 嵌入式 C++ 框架开发文档

> 平台：STM32F103C8T6（64KB Flash / 20KB RAM，Cortex-M3 @72MHz）
> 语言/工具链：C++17 + CMake + arm-none-eabi-gcc
> RTOS：FreeRTOS（CMSIS-RTOS v1 封装）
> 版本：v0.1（2026-11）

---

## 目录

1. [设计目标](#1-设计目标)
2. [整体架构](#2-整体架构)
3. [目录结构](#3-目录结构)
4. [接口说明](#4-接口说明)
5. [编码约定](#5-编码约定)
6. [如何新增一个模块](#6-如何新增一个模块)
7. [构建与烧录](#7-构建与烧录)
8. [已知限制](#8-已知限制)

---

## 1. 设计目标

### 1.1 要解决的问题

直接用 CubeMX 生成的代码写业务，很快会遇到四个问题：

| 问题 | 后果 |
|---|---|
| 业务代码里到处是 `HAL_I2C_Master_Transmit(...)` | 换 MCU 时全要重写 |
| 每个模块各自处理 HAL 返回值和超时 | 错误处理逻辑重复且不一致 |
| 全局变量 + 到处 `extern` | 依赖关系不可见，改一处崩一片 |
| 中断/任务/主循环混用 | 竞态难查 |

### 1.2 三条设计原则

**① 分层：依赖方向永远单向**

```
app  →  module  →  bsp  →  HAL
```

**只有 bsp 层允许出现 `HAL_xxx` 和 `stm32f1xx_hal.h`。**
module 和 app 层如果出现了 HAL 符号，就是设计错误。

**② 依赖注入：对象在装配层创建，使用者只拿引用**

```cpp
// 装配层（app_instances.cpp）—— 唯一知道"谁依赖谁"的地方
bsp::I2C       g_i2c_oled(&hi2c1, 0x3C);
module::Oled   g_oled(g_i2c_oled);
app::AppDisplay g_disp(g_oled, g_imu, g_algro);
```

**③ 构造函数不碰硬件**

全局对象在 `main()` 之前构造，那时外设还没初始化。所有硬件操作放在显式的 `Init()` 里，由 `App_Init()` 统一调用。

---

## 2. 整体架构

### 2.1 分层架构图

```
╔════════════════════════════════════════════════════════════════════════╗
║                           应用层  app/                                 ║
║                                                                        ║
║   ┌──────────────────┐  ┌──────────────────┐  ┌──────────────────┐    ║
║   │  AppDisplay      │  │  AppControl      │  │  AppComm         │    ║
║   │  IMU采样+页面渲染 │  │  云台控制环(PD)   │  │  蓝牙命令解析     │    ║
║   │  5ms / 100ms     │  │  5ms             │  │  10ms            │    ║
║   └────────┬─────────┘  └────────┬─────────┘  └────────┬─────────┘    ║
║            │                     │                     │               ║
║   ┌────────▼─────────────────────▼─────────────────────▼─────────┐    ║
║   │            app_instances.cpp  （对象装配 + 上电流程）          │    ║
║   └──────────────────────────────────────────────────────────────┘    ║
╚════════════════════════════════════╤═══════════════════════════════════╝
                                     │ 只依赖接口，不依赖 HAL
╔════════════════════════════════════▼═══════════════════════════════════╗
║                          模块层  modules/                              ║
║                                                                        ║
║   ┌──────────────┐  ┌──────────────┐  ┌──────────────┐  ┌──────────┐  ║
║   │  MPU6050     │  │  Oled        │  │  Motor       │  │  Algro   │  ║
║   │  寄存器序列   │  │  绘图原语     │  │  协议组帧解析 │  │  互补滤波 │  ║
║   │  量程/校准    │  │  显存+刷新    │  │  状态机      │  │  姿态解算 │  ║
║   └──────┬───────┘  └──────┬───────┘  └──────┬───────┘  └────┬─────┘  ║
╚══════════╪═════════════════╪═════════════════╪═══════════════╪════════╝
           │                 │                 │               │
╔══════════▼═════════════════▼═════════════════▼═══════════════▼════════╗
║                          板级层  bsp/                                  ║
║   ┌──────────────┐  ┌──────────────┐  ┌──────────────┐  ┌──────────┐  ║
║   │  I2C         │  │  USART       │  │  CAN         │  │ ErrorCode│  ║
║   │  超时+总线恢复│  │  阻塞发/轮询收│  │  过滤器/MBox  │  │ 统一错误码│  ║
║   └──────┬───────┘  └──────┬───────┘  └──────┬───────┘  └──────────┘  ║
╚══════════╪═════════════════╪═════════════════╪═════════════════════════╝
           │                 │                 │
╔══════════▼═════════════════▼═════════════════▼═════════════════════════╗
║              硬件抽象层  STM32F1xx HAL  (CubeMX 生成)                   ║
╚═════════════════════════════════════════════════════════════════════════╝
```

### 2.2 对象装配图（静态全局对象）

```
                      ┌──────────────┐
                      │  CubeMX 生成  │
                      │  hi2c1       │
                      │  huart1/2/3  │
                      └──────┬───────┘
                             │ 指针
        ┌────────────────────┼────────────────────┐
        ▼                    ▼                    ▼
  ┌───────────┐        ┌───────────┐        ┌───────────┐
  │ bsp::I2C  │        │bsp::USART │        │bsp::USART │
  │ g_i2c_oled│        │g_pitch_uart│       │ g_bt_uart │
  │ g_i2c_imu │        │g_yaw_uart  │       └─────┬─────┘
  └─────┬─────┘        └─────┬─────┘             │
        │ 引用                │ 引用               │ 引用
   ┌────┴─────┐        ┌─────┴──────┐             │
   ▼          ▼        ▼            ▼             │
┌───────┐ ┌────────┐ ┌─────────┐ ┌─────────┐      │
│ Oled  │ │MPU6050 │ │ Motor   │ │ Motor   │      │
│g_oled │ │g_imu   │ │g_pitch  │ │g_yaw    │      │
└───┬───┘ └───┬────┘ └────┬────┘ └────┬────┘      │
    │         │           │           │           │
    │         ▼           │           │           │
    │    ┌────────┐       │           │           │
    │    │ Algro  │       │           │           │
    │    │g_algro │       │           │           │
    │    └───┬────┘       │           │           │
    │        │            │           │           │
    ▼        ▼            ▼           ▼           ▼
  ┌─────────────────────────────────────────────────┐
  │   AppDisplay(g_oled,g_imu,g_algro)               │
  │   AppControl(g_algro,g_yaw,g_pitch)              │
  │   AppComm(g_bt_uart, g_ctrl, g_algro)            │
  └─────────────────────────────────────────────────┘
```

**要点**：所有依赖都是**引用**（`T&`），不是指针。引用不能为空，编译期就保证"对象一定存在"。

### 2.3 任务与资源访问矩阵

| 资源 | displayTask | ctrlTask | commTask | safetyTask |
|---|---|---|---|---|
| **I2C1**（OLED+MPU） | ✅ **独占** | — | — | — |
| **USART1**（pitch） | — | ✅ 独占 | — | — |
| **USART2**（yaw） | — | ✅ 独占 | — | — |
| **USART3**（蓝牙） | — | — | ✅ 独占 | — |
| `g_algro`（姿态缓存） | 写 | 读 | 读 | — |
| `g_ctrl`（控制状态） | 读 | 写 | 写 | — |

**设计原则：同一资源只有一个任务访问 → 全程不需要互斥量。**

少数跨任务共享的（`g_algro`、`g_ctrl`）都是"单写多读 + 单字/结构体赋值"，在 Cortex-M3 上是原子的或可容忍的，不会造成撕裂。

### 2.4 数据流

```
                 ┌──────────────────────────────────────────┐
   每 5ms ──────►│ displayTask:  imu.Update() → algro.Update()│
                 │               （唯一访问 I2C1 的地方）      │
                 └───────────────┬──────────────────────────┘
                                 │ 写入 g_algro（姿态 + 角速度缓存）
                 ┌───────────────▼──────────────────────────┐
   每 5ms ──────►│ ctrlTask:  g_pitch.Pump() / g_yaw.Pump()  │
                 │            g_ctrl.Step()                  │
                 │              读 g_algro，算 u，SetVel()     │
                 └───────────────┬──────────────────────────┘
                                 │ UART 帧
                 ┌───────────────▼──────────────────────────┐
                 │ 电机内部 FOC：速度环 + 电流环（几 kHz）    │
                 └───────────────┬──────────────────────────┘
                                 │ 转矩
                 ┌───────────────▼──────────────────────────┐
                 │ 云台转动 → MPU6050 测量 → 闭环            │
                 └──────────────────────────────────────────┘

   每 10ms ──────► commTask: g_comm.Step()
                            收蓝牙命令 → 改 g_ctrl 的目标/参数
```

---

## 3. 目录结构

```
helios_gimbal/
├── Core/
│   ├── Inc/                        ← CubeMX 生成 + 配置头
│   │   ├── main.h
│   │   ├── FreeRTOSConfig.h        ★ 手改过（堆 8192、INCLUDE_vTaskDelayUntil）
│   │   └── stm32f1xx_hal_conf.h
│   │
│   ├── Src/                        ← CubeMX 生成
│   │   ├── main.c                  调用 App_Init() / App_Start()
│   │   ├── stm32f1xx_hal_msp.c     外设时钟/引脚/中断
│   │   ├── stm32f1xx_it.c          中断向量
│   │   ├── freertos.c              RTOS 初始化
│   │   └── ...
│   │
│   ├── bsp/                        ← ★ 板级支持包（唯一接触 HAL 的层）
│   │   ├── error.hpp               统一错误码 + 转字符串
│   │   ├── I2C.hpp / .cpp          I2C 封装（超时、总线恢复）
│   │   ├── USART.hpp / .cpp        串口封装（阻塞发 + 裸寄存器轮询收）
│   │   └── CAN.hpp / .cpp          CAN 封装（过滤器、Mailbox）
│   │
│   ├── modules/                    ← ★ 设备语义层
│   │   ├── MPU6050.hpp / .cpp      六轴 IMU（量程、DLPF、校准、方差自检）
│   │   ├── OLED.hpp / .cpp         SSD1306（显存 + 刷新）
│   │   ├── OLED_data.hpp / .cpp    字库
│   │   ├── motor.hpp / .cpp        闭环步进协议（组帧/解析/状态机）
│   │   └── algro.hpp / .cpp        互补滤波姿态解算
│   │
│   └── app/                        ← ★ 应用层
│       ├── app_instances.cpp       对象装配 + App_Init/App_Start + 任务入口
│       ├── app_display.hpp / .cpp  页面渲染（4 页轮播）
│       ├── app_control.hpp / .cpp  云台控制环（PD + 前馈）
│       └── app_comm.hpp / .cpp     蓝牙命令解析
│
├── Drivers/                        ← ST HAL 库（CubeMX，勿改）
├── Middlewares/                    ← FreeRTOS（CubeMX，勿改）
├── docs/                           ← 文档
│   ├── report.md                   考核报告
│   └── framework.md                本文档
├── CMakeLists.txt                  ★ 新增源文件要在这里登记
├── helios_gimbal.ioc               CubeMX 工程文件
└── STM32F103C8Tx_FLASH.ld          链接脚本
```

### 3.1 每个目录的职责边界

| 目录 | 允许 | 禁止 |
|---|---|---|
| `bsp/` | 包含 `stm32f1xx_hal.h`、调用 `HAL_*`、操作寄存器 | 包含业务逻辑、`#include "app_*"` |
| `modules/` | 包含 `bsp/*.hpp`、设备寄存器地址、协议常量 | 包含 `stm32f1xx_hal.h`、包含 `app_*` |
| `app/` | 包含 `modules/*.hpp`、`bsp/error.hpp` | 包含 `stm32f1xx_hal.h`（除 `main.h` 里的句柄声明） |
| `Core/Src/`,`Drivers/` | CubeMX 生成 | 手工大幅修改 |

**验证方法**：`grep -r "HAL_" Core/modules Core/app` 应该只在 `app_instances.cpp` 里出现少数几处句柄声明。

---

## 4. 接口说明

### 4.1 bsp 层

#### 4.1.1 `bsp::ErrorCode`（error.hpp）

所有操作统一返回这个枚举，**没有异常、没有返回值混合**。

```cpp
enum class ErrorCode
{
    OK = 0,
    ERROR_TimeOut,           // 超时（无应答）
    ERROR_Busy,              // 设备忙 / 状态不允许
    ERROR_Init_Failed,       // 初始化失败（参数非法等）
    ERROR_HAL_ERROR,         // HAL 返回了错误
    ERROR_Calibration_Failed // 校准失败（方差过大）
};

constexpr const char* ErrorCodeToString(ErrorCode code);
```

**使用约定**：

```cpp
bsp::ErrorCode r = drv.Init();
if (r != bsp::ErrorCode::OK) { /* 处理 */ }
```

**不要**用 `bool` 返回（丢失错误类型），**不要**用异常（嵌入式禁用 RTTI/异常）。

---

#### 4.1.2 `bsp::I2C`（I2C.hpp）

```cpp
enum class I2Cmode { BLOCK, IT, DMA };

explicit I2C(I2C_HandleTypeDef* hi2c, uint16_t dev_addr_7bit);

void          Setmode(I2Cmode mode);
ErrorCode     Transmit(const uint8_t* data, uint16_t size);
ErrorCode     Receive(uint8_t* data, uint16_t size);
ErrorCode     Mem_Write(uint16_t mem_addr, const uint8_t* data, uint16_t mem_size);
ErrorCode     Mem_Read(uint16_t mem_addr, uint8_t* data, uint16_t mem_size);
```

| 方法 | 说明 |
|---|---|
| 构造函数 | 只保存句柄和 7 位地址，**不初始化硬件** |
| `Transmit` | 向从机写一段数据（用于 OLED 的命令/数据） |
| `Receive` | 从从机读一段数据 |
| `Mem_Write` | 写从机寄存器（内部自动加寄存器地址） |
| `Mem_Read` | 读从机寄存器（内部自动重新 START） |

**注意**：地址参数是**7 位**，驱动内部会自动 `<< 1`。

**示例**（MPU6050 读寄存器）：

```cpp
bsp::I2C g_i2c_imu(&hi2c1, 0x68);      // 7 位地址
uint8_t who;
g_i2c_imu.Mem_Read(0x75, &who, 1);     // 读 WHO_AM_I
```

---

#### 4.1.3 `bsp::USART`（USART.hpp）

```cpp
enum class USARTmode { BLOCK, IT, DMA };

explicit USART(UART_HandleTypeDef* huart, uint8_t* rx_buff, uint16_t rx_buff_size);
~USART();

void      Setmode(USARTmode mode);

ErrorCode Transmit(const uint8_t* data, uint16_t size);   // 阻塞发送
ErrorCode Receive(uint8_t* data, uint16_t size);
ErrorCode StartRecive();                                   // 启动后台接收

void      ResetRx();
uint8_t*  GetRxBuffer();
uint16_t  GetRxLen() const;

uint16_t  PollRaw(uint8_t* out, uint16_t max);             // 裸寄存器轮询收
ErrorCode SendRaw(const uint8_t* data, uint16_t size);     // 裸寄存器发送
```

**两套收发方式，用途不同**：

| 方式 | 方法 | 适用场景 |
|---|---|---|
| **HAL 阻塞** | `Transmit` / `Receive` | 少量数据、对时序不敏感（打印调试、蓝牙） |
| **裸寄存器** | `SendRaw` / `PollRaw` | 问答式短帧、要求低延迟（电机协议） |

**为什么需要裸寄存器版**：

```
电机的应答只有 4 字节、耗时 0.35ms
HAL 的状态机 + 中断回调 需要"总线安静"才触发
短帧容易错过 → 改用"发完立刻紧循环读 SR/DR"
```

**`PollRaw` 的关键实现细节**：

```cpp
const uint8_t b = (uint8_t)(u->DR & 0xFFu);
out[n++] = b;      // 读 DR 同时清 RXNE/ORE，字节必须收下
```

STM32F1 上发生 ORE 时，`DR` 里保留的是**先前收到的有效字节**，被硬件丢掉的是"新到的那个"。所以不能因为 ORE 就丢弃。

**示例**：

```cpp
uint8_t frame[16];
uint16_t n = g_bt_uart.PollRaw(frame, sizeof(frame));   // 有多少收多少，不阻塞
```

---

#### 4.1.4 `bsp::CAN`（CAN.hpp）

预留，本版本未使用。接口与 I2C/USART 一致：`Init` / `Send` / `Receive`，返回 `ErrorCode`。

---

### 4.2 module 层

#### 4.2.1 `module::MPU6050`

```cpp
struct PhyData
{
    int16_t  raw_acc[3];      // 原始值
    int16_t  raw_gyro[3];
    float    acc_g[3];        // 换算后（g）
    float    gyro_dps[3];     // 换算后（°/s，已扣零偏）
    float    temp_c;
    uint32_t timestamp_ms;
};

explicit MPU6050(bsp::I2C& i2c);

ErrorCode Init();                              // 配置量程/DLPF，验证 WHO_AM_I
ErrorCode Update();                            // 读一帧数据（阻塞 ~1ms）
ErrorCode Calibrate(uint16_t n_samples = 1000); // 静止采样求零偏 + 方差自检

const PhyData& GetSample()  const;
bool          IsReady()     const;
uint32_t      ErrorCount()  const;
float         LastVariance() const;
ErrorCode     ReadReg8(uint8_t reg, uint8_t& value);
```

**当前配置**：

| 寄存器 | 值 | 含义 |
|---|---|---|
| `0x1A` | `0x05` | DLPF 10Hz（降噪优先） |
| `0x1B` | `0x08` | 陀螺 ±500°/s，65.5 LSB/(°/s) |
| `0x1C` | `0x08` | 加速度 ±4g，8192 LSB/g |

**`Calibrate` 的自检逻辑**：

```cpp
计算 500 次采样的均值（零偏）和方差
方差 > 1.0  → 判定"采样期间在动" → 返回 ERROR_Calibration_Failed，不写入零偏
方差 ≤ 1.0  → 正常，写入零偏
```

**为什么需要**：如果校准时云台在动，零偏会算错，之后陀螺积分会持续漂移。

**示例**：

```cpp
if (g_imu.Init() == bsp::ErrorCode::OK)
{
    g_imu.Calibrate(500);          // 必须静止！
}
```

---

#### 4.2.2 `module::Oled`

```cpp
explicit Oled(bsp::I2C& bus, uint8_t addr = 0x3C);

ErrorCode Init();
void OLED_Update();                                        // 把显存推到屏幕（~25ms）
void OLED_Clear();
void OLED_ClearArea(int16_t X, int16_t Y, uint8_t W, uint8_t H);

void OLED_ShowChar      (int16_t X, int16_t Y, char c);
void OLED_ShowString    (int16_t X, int16_t Y, const char* s, uint8_t font);
void OLED_ShowNum       (int16_t X, int16_t Y, uint32_t num, uint8_t len, uint8_t font);
void OLED_ShowSignedNum (int16_t X, int16_t Y, int32_t num, uint8_t len, uint8_t font);
void OLED_ShowFloatNum  (int16_t X, int16_t Y, float num, uint8_t int_len, uint8_t frac_len, uint8_t font);
void OLED_ShowImage     (int16_t X, int16_t Y, uint8_t W, uint8_t H, const uint8_t* img);
```

**工作模型**：所有 `Show*` 只改内部 `buffer_[1024]`（1KB 显存），**不产生 I2C 流量**。必须调用 `OLED_Update()` 才真正刷屏。

**为什么这样设计**：

```
逐字符刷屏：128×64 需要几百次 I2C 传输
显存 + 整屏刷新：1KB 一次性推送，约 25ms
```

**注意**：`OLED_ShowNum` 是**十进制**。调试时想显示十六进制要自己转换（这是踩过的坑：`HAL_I2C_STATE_READY` = 0x20 显示成 `32`）。

---

#### 4.2.3 `module::Motor`

```cpp
struct MotorConfig
{
    uint8_t  node_id;          // 电机地址（点对点可用 1）
    uint16_t pulses_per_rev;   // 3200 = 16细分 × 200步
    uint16_t max_rpm;          // 软件限速
    uint8_t  accel;            // 加速档位：0=不用曲线，越大越慢
    uint32_t timeout_ms;       // 回帧超时
};

struct MotorFeedback
{
    int32_t  pos_raw;
    uint8_t  status;
    uint8_t  homing_status;
    uint32_t stamp_ms;
    float    pos_deg;
    float    vel_rpm;
    float    current_a;
};

enum class MotorStatus : uint8_t { ready, fault, homing, offline, idle };

Motor(bsp::USART& uart, const MotorConfig& config);

/* ---- 通信 ---- */
ErrorCode Ping(MotorInfo& out);        // 握手（地址 1 → 广播，自动尝试）
ErrorCode Init();                      // 下发 7 项参数配置
void      Poll(uint32_t now_ms);       // 超时检测（周期调用）
void      Pump();                      // ★ 收字节 + 切帧 + 分发（必须周期调用）

/* ---- 控制 ---- */
ErrorCode Enable(bool on);             // F3 AB 00/01：松轴 / 锁轴
ErrorCode SetVel(float rpm);           // F6：速度模式（主控制命令）
ErrorCode SetPos(float deg, uint16_t move_rpm, uint16_t accel);  // 位置模式
ErrorCode Stop();                      // FE 98：立即停止
ErrorCode Home();
ErrorCode Setzero();
ErrorCode ClearFault();

/* ---- 观测 ---- */
const MotorFeedback& GetFeedback() const;
MotorStatus          GetStatus()   const;
bool                 Isready()     const;
fault_reason         fault()       const;
uint16_t             RxByteCount() const;      // 诊断
uint8_t              DbFrameByte(uint8_t i) const;
```

**`Pump()` 是必须周期性调用的**：

```
Motor 自己不做接收。上层每 5ms 调一次 Pump()，
它去 PollRaw 读串口，按功能码查长度切帧，再分发给状态机。
```

**为什么不用中断**：问答式通信，用中断需要"总线安静"才能回调，短帧容易错过；紧循环轮询更可靠，且不需要处理竞态。

**`SetVel` 的加速档位陷阱**（Emm 固件）：

| `accel` | 行为 |
|---|---|
| `0` | 不使用曲线，**瞬间到速度** |
| `1` | **最慢**（加速度最小） |
| `255` | 最快 |

**反直觉**：数值越大越快。用 10 挡减速要好几秒，看起来像"停不下来"。**停车时应用 0 挡。**

**示例**：

```cpp
module::Motor g_yaw(g_yaw_uart, {0x01, 3200, 100, 10, 200});

g_yaw.Ping(info);          // 握手
g_yaw.Init();              // 配置
g_yaw.Enable(true);        // 锁轴

// 控制循环（5ms）
g_yaw.Pump();              // ← 必须先收
g_yaw.SetVel(-3.5f);       // ← 再发
```

---

#### 4.2.4 `module::Algro`

```cpp
struct Attitude { float roll, pitch, yaw; };   // 单位：度

Algro();
void     Update(const PhyData& imu_data);      // 每 5ms 调一次
Attitude GetAttitude() const;                  // 按值返回快照
float    GyroRate(uint8_t axis) const;         // axis: 0=X 1=Y 2=Z，°/s
```

**算法**：

```cpp
pitch = α·(pitch + gyro_y·dt) + (1-α)·pitch_acc     // α = 0.98
roll  = α·(roll  + gyro_x·dt) + (1-α)·roll_acc
yaw   = yaw + gyro_z·dt                              // 纯积分，无修正
```

**`GetAttitude()` 为什么按值返回**：

```
按值返回 = 拍快照，一拍内数据不会中途变化
按引用返回 = 拿到的"活窗口"，跨字段计算会出现时间不一致
```

**`GyroRate` 存在的意义**：控制环的 D 项需要角速度。这样控制任务只读缓存，**完全不碰 I2C**。

**yaw 会漂移**：MPU6050 没有磁力计，yaw 只有陀螺积分。零偏残余 ~0.1°/s → 每分钟漂 6°。这是硬件限制。

---

### 4.3 app 层

#### 4.3.1 `app::AppDisplay`

```cpp
AppDisplay(module::Oled& oled, module::MPU6050& imu, module::Algro& algro);

ErrorCode Init();
void      Step();        // 每 5ms 调一次
```

**内部节奏**：

| 周期 | 动作 |
|---|---|
| **5ms** | `imu.Update()` + `algro.Update()`（采样） |
| **100ms** | 渲染当前页 |
| **4000ms** | 切换页面 |

**4 个页面**：加速度（g）/ 角速度（°/s）/ 姿态（°）/ 原始寄存器。

**它是唯一访问 I2C1 的模块**（OLED 和 MPU 共用总线的解决方案）。

---

#### 4.3.2 `app::AppControl`

```cpp
AppControl(module::Algro& algro, module::Motor& yaw, module::Motor& pitch);

void Step(uint32_t now_ms);       // 每 5ms 调一次
void Enable(bool on);
bool Enabled() const;

/* 目标 */
void  SetTarget(float yaw_deg, float pitch_deg);       // 绝对角（自动归一+软限位）
void  JogTarget(float dyaw, float dpitch);             // 相对转动
void  SetTargetRate(float yaw_dps, float pitch_dps);   // 目标角速度前馈
void  SetLimits(float ymin, float ymax, float pmin, float pmax);
float TargetYaw()   const;
float TargetPitch() const;

/* 前馈 */
void  SetGravityFf(float rpm, float sign);             // 重力补偿（只 pitch）
void  SetDob(float gain, float alpha);                 // 扰动观测器
float DobYaw()   const;
float DobPitch() const;

/* 观测 */
float YawCmd()   const;    // 当前 yaw 输出（RPM）
float PitchCmd() const;
```

**控制律**：

```
u = Kp·e − Kd·ω          // ① 反馈：P + 角速度阻尼
  + rate_ff/6            // ② 前馈：目标角速度
  + G·cos(pitch)         // ③ 前馈：重力补偿（仅 pitch）
  + K_dob·d̂              // ④ 前馈：扰动观测器
  → clamp(±kMaxRpm) → × SIGN
```

**四个保护**：

| 保护 | 值 | 目的 |
|---|---|---|
| 死区 | 0.5° | 电机速度分辨率是整数 RPM，小误差会微抖 |
| 限幅 | ±3 RPM | 算法出错时不会飞出去 |
| 大误差保护 | 60° | 被卡住时不硬顶堵转 |
| 软限位 | 可配 | 防止撞机械限位 |
| 目标变化率 | 2°/拍 | 目标突变时平滑过渡 |

**`Enable(true)` 会把目标对齐当前姿态**——上力矩瞬间不会往老目标猛拉。要回零请发 `H`。

---

#### 4.3.3 `app::AppComm`

```cpp
AppComm(bsp::USART& uart, AppControl& ctrl, module::Algro& algro);

void Step();      // 每 10ms 调一次
void Boot();      // 上电欢迎语
```

**命令表**（文本协议，`\n` 或 `\r` 结尾）：

| 命令 | 作用 | 示例 |
|---|---|---|
| `Y <deg>` | 绝对 yaw 目标 | `Y 30` |
| `P <deg>` | 绝对 pitch 目标 | `P -10` |
| `A` | 就地对齐（目标=当前姿态） | `A` |
| `H` | 回中 | `H` |
| `E` | 使能 | `E` |
| `Z` | 停车+松轴 | `Z` |
| `G <rpm>` | 重力前馈系数 | `G 1.5` |
| `D <gain> <alpha>` | 扰动观测器 | `D 0.8 0.05` |
| `R <dps>` | 目标角速度前馈 | `R 20` |
| `L <y0> <y1> <p0> <p1>` | 软限位 | `L -90 90 -30 30` |
| `?` | 查询状态 | `?` |

**`?` 的返回格式**：

```
S Y-12.3 P4.5 y0.0 p0.0 c-3.2 d1.1 e1
  │  │      │    │    │    │    └ 使能(0/1)
  │  │      │    │    │    └───── pitch 输出 RPM
  │  │      │    │    └────────── yaw 输出 RPM
  │  │      │    └─────────────── 目标pitch
  │  │      └──────────────────── 目标yaw
  │  └─────────────────────────── 当前 pitch
  └────────────────────────────── 当前 yaw
```

**为什么不用 `sprintf`**：newlib 的浮点格式化会拉进几 KB 代码。手写 `ParseF` / `AppendF1` / `AppendInt` 只要 80 行。

---

## 5. 编码约定

### 5.1 命名

| 对象 | 规则 | 例 |
|---|---|---|
| 类 / 结构体 | 大驼峰 | `MPU6050`、`MotorConfig`、`AppControl` |
| 成员函数 | 大驼峰 | `GetAttitude()`、`SetVel()` |
| 成员变量 | 小写下划线结尾 | `algro_`、`cmd_yaw_`、`rx_len_` |
| 局部变量 | 小写 | `e_yaw`、`raw` |
| 常量 | `k` 前缀 + 大驼峰 | `kMaxRpm`、`kChecksum` |
| 全局对象 | `g_` 前缀 | `g_i2c_oled`、`g_ctrl` |
| 枚举类 | 大驼峰 | `ErrorCode`、`MotorStatus` |

### 5.2 浮点字面量必须带 `f`

```cpp
constexpr float kMaxRpm = 3.0f;      // ✅
constexpr float kMaxRpm = 3.0;       // ❌ 是 double，F103 上慢 3~5 倍
```

**同理**：用 `sqrtf` / `atan2f` / `fabsf` / `fmodf` / `cosf`，不要用 `sqrt` / `atan2` / `fabs`。

**验证**：编译时加 `-Wdouble-promotion`，有隐式提升会报警告。

### 5.3 `const` 的正确用法

```cpp
float  Clamp(float v, float lim) const;    // ✅ 不修改对象
Attitude GetAttitude() const;              // ✅ getter
void   Step(uint32_t now);                 // ❌ 会改成员，不能加 const
void   Enable(bool on);                    // ❌ 会改成员，不能加 const
```

### 5.4 初始化约定

```cpp
// ✅ 引用成员必须在初始化列表绑定
AppControl::AppControl(Algro& a, Motor& y, Motor& p)
    : algro_(a), yaw_(y), pitch_(p) { }

// ❌ 函数体赋值 → 编译错误（引用不能重新绑定）
AppControl::AppControl(Algro& a) { algro_ = a; }
```

### 5.5 禁止事项

| 禁止 | 原因 |
|---|---|
| 异常（`throw`） | 嵌入式默认关闭，代码体积暴涨 |
| RTTI（`dynamic_cast`） | 同上 |
| `new` / `delete` | 堆碎片，本项目用静态对象 |
| `printf` / `sprintf` 浮点 | 拉进几 KB newlib 代码 |
| 在构造函数里操作硬件 | 全局对象构造时外设未初始化 |
| `HAL_Delay` 出现在控制任务 | 阻塞调度器 |

---

## 6. 如何新增一个模块

以新增"舵机驱动"为例。

### 步骤 1：确定层次

| 问题 | 答案 → 层次 |
|---|---|
| 需要直接调 `HAL_*` 吗？ | 需要 → 可能要加 bsp |
| 只是协议/寄存器语义？ | 是 → **module** |
| 包含业务判断（比如"打到限位就停"）？ | 是 → **app** |

舵机用 PWM → 需要 `HAL_TIM_PWM_Start` → 先加 **bsp::PWM**，再写 **module::Servo**。

### 步骤 2：写 bsp 层（如果需要）

```cpp
// Core/bsp/PWM.hpp
#pragma once
#include "stm32f1xx_hal.h"
#include "error.hpp"

namespace bsp
{
class PWM
{
public:
    explicit PWM(TIM_HandleTypeDef* htim, uint32_t channel);

    ErrorCode Start();
    ErrorCode SetPulse(uint16_t pulse_us);   // 单位微秒，内部换算 CCR

private:
    TIM_HandleTypeDef* htim_;
    uint32_t           channel_;
};
}
```

**要点**：只用 `ErrorCode` 返回，不暴露 HAL 状态机细节。

### 步骤 3：写 module 层

```cpp
// Core/modules/servo.hpp
#pragma once
#include "PWM.hpp"

namespace module
{
class Servo
{
public:
    explicit Servo(bsp::PWM& pwm);

    bsp::ErrorCode Init();                       // 中位对齐
    bsp::ErrorCode SetAngle(float deg);          // -90 ~ +90

private:
    bsp::PWM& pwm_;
};
}
```

**要点**：构造函数只存引用，`Init()` 才操作硬件。

### 步骤 4：登记到 CMakeLists

```cmake
set(SOURCES
    Core/bsp/PWM.cpp
    Core/modules/servo.cpp
    ...
)
```

**忘了这一步的典型症状**：`undefined reference to 'bsp::PWM::Start()'`。

### 步骤 5：在装配层创建

```cpp
// Core/app/app_instances.cpp
bsp::PWM      g_pwm_servo(&htim3, TIM_CHANNEL_1);
module::Servo g_servo(g_pwm_servo);

extern "C" void App_Init(void)
{
    ...
    g_pwm_servo.Start();
    g_servo.Init();
    ...
}
```

### 步骤 6：自检清单

```
□ module/app 层没有出现 #include "stm32f1xx_hal.h"
□ 所有函数返回 bsp::ErrorCode
□ 构造函数没有操作硬件
□ 浮点字面量都带 f
□ 已加入 CMakeLists 的 SOURCES
□ 已在 app_instances.cpp 里创建并初始化
□ 编译无 warning（-Wall -Wextra）
```

---

## 7. 构建与烧录

### 7.1 编译

```bash
cmake --build build/Debug
```

**输出**：

```
RAM:   14360 B / 20 KB  (70%)
FLASH: 54716 B / 64 KB  (83%)
```

**注意**：`cmake --build` 只编译，**不烧录**。

### 7.2 烧录

```bash
# 方式一：ST-Link
st-flash write build/Debug/Helios_Framework.elf 0x8000000

# 方式二：OpenOCD
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
        -c "program build/Debug/Helios_Framework.elf verify reset exit"
```

### 7.3 强制重新编译

CubeMX 重新生成后，或从备份恢复文件后，ninja 可能因为**时间戳比 .obj 旧**而认为"不用重编"：

```powershell
Get-ChildItem Core -Recurse -Include *.cpp,*.hpp | ForEach-Object { $_.LastWriteTime = Get-Date }
cmake --build build/Debug
```

### 7.4 编译选项建议

```cmake
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    -Wall -Wextra
    -Wdouble-promotion      # 抓 float 被隐式提升成 double
    -Wfloat-conversion
)
```

---

## 8. 已知限制

| 限制 | 原因 | 影响 / 缓解 |
|---|---|---|
| **yaw 会漂移** | MPU6050 无磁力计，yaw 只有陀螺积分 | ~6°/分钟。可用 `A` 命令就地重对齐 |
| **控制环读到的姿态最多旧 25ms** | I2C1 被 OLED 独占，采样在显示任务 | 若 D 项效果差，可改为"IMU 采样放控制任务 + 互斥量" |
| **电机速度分辨率 1 RPM** | Emm 固件默认单位 | 可开电机菜单 `S_Vel_IS`（速度 ×10） |
| **UART 无硬件流控** | 未接 RTS/CTS | 高速大数据量时可能丢字节 |
| **I2C 总线易死锁** | 从机被复位打断会拉低 SDA | 已加 `I2C1_BusRecover()`；注意死锁时**必须断电**，按 reset 无效 |
| **两个设备共用 I2C1** | STM32F103C8 只有 2 个 I2C | 地址不冲突（0x3C / 0x68），靠任务独占避免竞态 |

---

## 附录 A：常见错误对照表

| 现象 | 最可能的原因 |
|---|---|
| `undefined reference to ...` | 源文件没加进 `CMakeLists.txt` 的 `SOURCES` |
| 屏幕全黑 | I2C 总线被从机拉死（检查 SDA 电平，断电重启） |
| `HAL_Delay` 走不完 | 中断风暴（不用的外设要把 NVIC 中断关掉） |
| 任务卡死 / 不调度 | `FreeRTOSConfig.h` 的堆太小、`INCLUDE_vTaskDelayUntil` 为 0 |
| 串口收到一堆乱码 | 波特率不匹配 / 没共地 / TX-RX 接反 |
| `RAM/FLASH` 超了 | 关掉诊断代码（`#define MOTOR_DIAG 0`）、减少 `printf` |

## 附录 B：关键文件清单

| 文件 | 作用 | 改它的时机 |
|---|---|---|
| `Core/Inc/FreeRTOSConfig.h` | RTOS 配置（堆、API 开关） | CubeMX 重新生成后**必须检查** |
| `Core/app/app_instances.cpp` | 对象装配 + 上电流程 | 新增/删除模块时 |
| `CMakeLists.txt` | 源文件清单 | 新增源文件时 |
| `Core/bsp/*.hpp` | 硬件接口 | 新增外设时 |
| `Core/modules/*.hpp` | 设备接口 | 新增设备时 |
| `Core/app/app_control.cpp` | 控制参数 | 调参时 |

---

*文档结束。代码位于 `D:\stm32cubemx\helios_gimbal`，架构分三层：`bsp` → `modules` → `app`。*
