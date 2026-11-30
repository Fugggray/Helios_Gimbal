#include "main.h"

#include "cmsis_os.h"

#include "I2C.hpp"
#include "USART.hpp"
#include "MPU6050.hpp"
#include "OLED.hpp"
#include "algro.hpp"
#include "motor.hpp"
#include "app_display.hpp"
#include "app_comm.hpp"
#include "app_control.hpp"

/* 1 = 打开引脚探测 + 波特率扫描（约 20 秒启动）
   0 = 跳过，直接按 115200 干活（约 3 秒启动）
   代码保留，需要排障时改成 1 即可 */
#define MOTOR_DIAG 1

extern "C"
{
extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart1;      /* 电机 1：PA9 = TX, PA10 = RX */
extern UART_HandleTypeDef huart2;      /* yaw 电机：PA2 = TX, PA3 = RX */
extern UART_HandleTypeDef huart3;      /* 蓝牙：PB10 = TX, PB11 = RX */
}

namespace
{

/* OLED(0x3C) 和 MPU6050(0x68) 现在共用 I2C1（PB6/PB7），地址不冲突 */
bsp::I2C g_i2c_imu(&hi2c1, 0x68);
bsp::I2C g_i2c_oled(&hi2c1, 0x3C);

/* ---- 模块对象：必须先创建，后面 AppControl 要引用它们 ---- */
module::MPU6050 g_imu(g_i2c_imu);
module::Oled    g_oled(g_i2c_oled);
module::Algro   g_algro;

/* ---- 串口 + 电机 ----
   yaw   = USART2 (PA2 = TX, PA3 = RX)
   pitch = USART1 (PA9 = TX, PA10 = RX)          */
static uint8_t g_pitch_rx_buf[64];
static uint8_t g_yaw_rx_buf[64];

bsp::USART g_pitch_uart(&huart1, g_pitch_rx_buf, sizeof(g_pitch_rx_buf));
bsp::USART g_yaw_uart  (&huart2, g_yaw_rx_buf,   sizeof(g_yaw_rx_buf));

/* 地址 / 3200 脉冲每圈 / 最大 100RPM / 加速度档位 10 / 超时 200ms
   注意：两个电机各占一条独立串口（点对点），所以地址都可以保持出厂默认 1，
   不需要去电机菜单改 ID_Addr。 */
module::Motor g_pitch(g_pitch_uart, {0x01, 3200, 100, 10, 200});
module::Motor g_yaw  (g_yaw_uart,   {0x01, 3200, 100, 10, 200});

/* 蓝牙（HC-05）：USART3 = PB10/PB11 */
static uint8_t g_bt_rx_buf[64];
bsp::USART     g_bt_uart(&huart3, g_bt_rx_buf, sizeof(g_bt_rx_buf));

/* ---- 控制环：引用 algro 和两个电机（必须放在它们之后）---- */
app::AppControl g_ctrl(g_algro, g_yaw, g_pitch);
app::AppComm    g_comm(g_bt_uart, g_ctrl, g_algro);

app::AppDisplay g_disp(g_oled, g_imu, g_algro);

constexpr uint8_t  kFont = 16;
constexpr uint32_t kBaud = 115200u;

void ShowResult(int16_t x, int16_t y, bsp::ErrorCode code)
{
    g_oled.OLED_ShowString(x, y, (code == bsp::ErrorCode::OK) ? "OK" : "ER", kFont);
}

/* 用裸寄存器把串口定到 115200，绕开 HAL 状态机。
   （之前踩过坑：HAL_UART_DeInit/Init 之后再收发会失灵）
   USART1 挂 APB2，USART2/3 挂 APB1，时钟源不同。 */
void RawSetup(UART_HandleTypeDef* h)
{
    const uint32_t pclk = (h->Instance == USART1) ? HAL_RCC_GetPCLK2Freq()
                                                  : HAL_RCC_GetPCLK1Freq();

    USART_TypeDef* const u = h->Instance;

    u->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);
    u->BRR  = (uint16_t)((pclk + kBaud / 2u) / kBaud);
}

void I2C1_BusRecover()
{
    GPIO_InitTypeDef gi = {0};
    gi.Mode  = GPIO_MODE_OUTPUT_OD;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;

    gi.Pin = GPIO_PIN_6;                       /* I2C1_SCL */
    HAL_GPIO_Init(GPIOB, &gi);
    gi.Pin = GPIO_PIN_7;                       /* I2C1_SDA */
    HAL_GPIO_Init(GPIOB, &gi);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

    for (uint8_t i = 0; i < 9; ++i)            /* 9 个时钟脉冲 */
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    /* 发 STOP：SCL 高电平期间，SDA 由低变高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

    /* 交还给 I2C 外设 */
    HAL_I2C_DeInit(&hi2c1);
    HAL_I2C_Init(&hi2c1);
}

#if MOTOR_DIAG
/* ================= 第 1 步：线通没通（诊断）=================
   只把 PA10 临时改成 GPIO 输入，用下拉/上拉各读一次。
   PA10 是 USART1_RX（接电机 1 的 T/B/L）。
     D=1        → 线上有驱动源（电机 TX 在输出高电平）
     D=0 U=1    → 悬空
     D=0 U=0    → 被强拉低
*/
void DiagLine(uint32_t hold_ms)
{
    GPIO_InitTypeDef gi = {0};
    gi.Pin   = GPIO_PIN_10;
    gi.Mode  = GPIO_MODE_INPUT;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;

    gi.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &gi);
    HAL_Delay(3);
    const uint8_t d = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET) ? 1u : 0u;

    gi.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gi);
    HAL_Delay(3);
    const uint8_t u = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET) ? 1u : 0u;

    HAL_UART_DeInit(&huart1);
    HAL_UART_Init(&huart1);

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "PA10", kFont);
    g_oled.OLED_ShowString(48, 0, "D", kFont);
    g_oled.OLED_ShowNum(64, 0, d, 1, kFont);
    g_oled.OLED_ShowString(80, 0, "U", kFont);
    g_oled.OLED_ShowNum(96, 0, u, 1, kFont);
    g_oled.OLED_ShowString(0, 16, (d == 1u) ? "TX ACTIVE" : "TX NO DRIVE", kFont);
    g_oled.OLED_Update();
    HAL_Delay(hold_ms);
}

/* ================= 第 2 步：扫描电机 1 的波特率（诊断）================= */
uint32_t DiagScanBaud()
{
    static const uint32_t kBauds[9] = {115200, 9600, 19200, 25000, 38400,
                                       57600, 256000, 512000, 921600};

    const uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
    USART_TypeDef* const u = huart1.Instance;

    uint32_t found   = 0;
    uint16_t found_n = 0;
    uint8_t  found_buf[4] = {0, 0, 0, 0};

    u->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);

    for (uint8_t i = 0; i < 9 && found == 0; ++i)
    {
        u->BRR = (uint16_t)((pclk2 + kBauds[i] / 2u) / kBauds[i]);

        for (uint8_t a = 0; a < 2 && found == 0; ++a)
        {
            const uint8_t addr = (a == 0) ? 0x01u : 0x00u;
            const uint8_t q[3] = {addr, 0x3A, 0x6B};

            for (uint8_t t = 0; t < 4; ++t)
            {
                if (u->SR & (USART_SR_RXNE | USART_SR_ORE)) { (void)u->DR; }
                else { break; }
            }

            for (uint8_t k = 0; k < 3; ++k)
            {
                uint32_t guard = 200000u;
                while (!(u->SR & USART_SR_TXE) && --guard) { }
                u->DR = q[k];
            }

            uint16_t n = 0;
            uint8_t  tmp[4] = {0, 0, 0, 0};

            for (uint32_t spin = 0; spin < 700000u && n < 4; ++spin)
            {
                const uint32_t sr = u->SR;

                if (sr & (USART_SR_RXNE | USART_SR_ORE))
                {
                    const uint8_t b = (uint8_t)(u->DR & 0xFFu);

                    /* 读 DR 已同时清 RXNE/ORE。F1 上 ORE 时 DR 里是
                       "先前收到的那个字节"（有效），不能因为 ORE 就丢。 */
                    if (n < 4) { tmp[n++] = b; }
                }
            }

            /* 必须收到【4 字节的 3A 应答】：地址 + 3A + 状态 + 6B。
               只判"末尾是 0x6B 且长度>=3"会把自己发出去的查询
               (= 01 3A 6B，正好 3 字节) 当成成功，得到假结果。 */
            if (n == 4u && tmp[1] == 0x3A && tmp[3] == 0x6B)
            {
                found = kBauds[i];
                found_n = n;
                found_buf[0] = tmp[0];
                found_buf[1] = tmp[1];
                found_buf[2] = tmp[2];
                found_buf[3] = tmp[3];
            }
        }
    }

    g_oled.OLED_Clear();

    if (found != 0)
    {
        g_oled.OLED_ShowString(0, 0, "BAUD", kFont);
        g_oled.OLED_ShowNum(48, 0, found, 6, kFont);
        g_oled.OLED_ShowString(0, 16, "N", kFont);
        g_oled.OLED_ShowNum(16, 16, found_n, 2, kFont);

        for (uint8_t i = 0; i < found_n && i < 4; ++i)
        {
            g_oled.OLED_ShowNum((int16_t)(i * 30), 32, found_buf[i], 3, kFont);
        }
    }
    else
    {
        g_oled.OLED_ShowString(0, 0, "NO FRAME", kFont);
    }

    g_oled.OLED_Update();
    HAL_Delay(8000);

    return found;
}
#endif /* MOTOR_DIAG */

void App_Display_Task(void const* argument)
{
    (void)argument;

    for (;;)
    {
        g_disp.Step();
        osDelay(5);
    }
}

void App_Control_Task(void const* argument)
{
    (void)argument;

    uint32_t last = osKernelSysTick();

    for (;;)
    {
        g_pitch.Pump();                 /* 轮询收帧并分发 */
        g_yaw.Pump();

        const uint32_t now = HAL_GetTick();
        g_ctrl.Step(HAL_GetTick());             // 控制
        g_yaw.Poll(now);  g_pitch.Poll(now);
        osDelayUntil(&last, 5);
    }
}

void App_Comm_Task(void const* argument)
{
    (void)argument;

    for (;;)
    {
        osDelay(10);
    }
}

void App_Safety_Task(void const* argument)
{
    (void)argument;

    for (;;)
    {
        osDelay(20);
    }
}

}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wwrite-strings"
osThreadDef(displayTask, App_Display_Task, osPriorityLow,         0, 256);
osThreadDef(ctrlTask,    App_Control_Task, osPriorityAboveNormal, 0, 256);
osThreadDef(commTask,    App_Comm_Task,    osPriorityNormal,      0, 320);
osThreadDef(safetyTask,  App_Safety_Task,  osPriorityHigh,        0, 128);
#pragma GCC diagnostic pop

extern "C" void App_Init(void)
{
    /* ---------- 先救 I2C 总线（复位后从机可能还拉着 SDA） ---------- */
    I2C1_BusRecover();

    /* ---------- OLED ---------- */
    const bsp::ErrorCode r_oled = g_oled.Init();

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "OLED", kFont);
    ShowResult(64, 0, r_oled);
    g_oled.OLED_Update();

    /* ================= I2C1 扫描（临时诊断）=================
       把 I2C1(PB6/PB7) 上能应答的地址列出来，用来确认 MPU 有没有接上。
         期望看到：060（OLED 0x3C）  104（MPU 0x68）
         只看到 060 → MPU 没接到 I2C1 上（还插在旧的 PB10/PB11？）
         看到 105       → MPU 的 AD0 接高了，地址变成 0x69
       ======================================================= */
    {
        g_oled.OLED_ShowString(0, 16, "SCAN", kFont);

        uint8_t cnt = 0;
        for (uint8_t a = 0x08; a < 0x78 && cnt < 3; ++a)
        {
            if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 3) == HAL_OK)
            {
                g_oled.OLED_ShowNum((int16_t)(40 + cnt * 32), 16, a, 3, kFont);
                ++cnt;
            }
        }

        g_oled.OLED_ShowString(0, 32, "want 060/104", kFont);
        g_oled.OLED_Update();
        HAL_Delay(4000);
    }
    /* ======================================================= */

    /* ---------- IMU ---------- */
    const bsp::ErrorCode r_imu = g_imu.Init();

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 16, "IMU ", kFont);
    ShowResult(64, 16, r_imu);
    g_oled.OLED_Update();

#if MOTOR_DIAG
    DiagLine(8000);
    (void)DiagScanBaud();
#endif

    /* ---------- 电机串口用裸寄存器定到 115200 ---------- */
    RawSetup(&huart1);      /* pitch */
    RawSetup(&huart2);      /* yaw   */

    /* ---------- 蓝牙串口 ----------
       HC-05 / HC-06 出厂默认是 9600，不先用 AT 命令改的话，
       若这里设成 115200 就会完全收不到命令。
       所以蓝牙单独用 9600，避免还要先接 USB-TTL 发 AT。
       （如果模块已经改成 115200，把这里的 9600u 换成 115200u） */
    {
        USART_TypeDef* const u = huart3.Instance;

        u->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);

        const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();   /* USART3 挂 APB1 */
        u->BRR = (uint16_t)((pclk1 + 9600u / 2u) / 9600u);
    }

    /* 关键：我们完全不用串口中断（收发都是裸寄存器轮询），
       但 CubeMX 在 MspInit 里使能了 USART1/USART3 中断。
       电机一转就持续发数据，RX 溢出(ORE)会不断触发中断，
       中断风暴会把 CPU 占满 —— 表现就是"HAL_Delay 走不完、Stop() 执行不到"。
       所以这里把串口中断关掉。 */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    HAL_NVIC_DisableIRQ(USART3_IRQn);

    /* ---------- 唤醒电机 ----------
       电机不会跟着 STM32 复位。上一次运行结束时我们把它们置成了
       "不使能（松轴）"，复位后如果直接发查询，有些固件不响应。
       所以先给一个使能命令把它叫醒，再稍等一会儿。 */
    g_pitch.Enable(true);
    g_yaw.Enable(true);
    HAL_Delay(150);

    /* ---------- 电机 1：握手重试 5 次 ---------- */
    module::MotorInfo mi1{};
    bsp::ErrorCode r_ping1 = bsp::ErrorCode::ERROR_TimeOut;
    uint8_t ping1_ok = 0;
    uint16_t rx1_max = 0;

    for (uint8_t i = 0; i < 5; ++i)
    {
        r_ping1 = g_pitch.Ping(mi1);

        if (g_pitch.RxByteCount() > rx1_max) { rx1_max = g_pitch.RxByteCount(); }

        if (r_ping1 == bsp::ErrorCode::OK) { ping1_ok = i + 1; break; }
        HAL_Delay(60);
    }

    g_oled.OLED_ShowString(0, 32, "M1", kFont);
    ShowResult(32, 32, r_ping1);

    bsp::ErrorCode r_mot1 = bsp::ErrorCode::ERROR_TimeOut;

    if (r_ping1 == bsp::ErrorCode::OK)
    {
        for (uint8_t i = 0; i < 3; ++i)
        {
            r_mot1 = g_pitch.Init();
            if (r_mot1 == bsp::ErrorCode::OK) { break; }
            HAL_Delay(40);
        }
    }

    ShowResult(64, 32, r_mot1);
    g_oled.OLED_Update();

    /* ---------- 电机 2：同样重试 5 次 ---------- */
    module::MotorInfo mi2{};
    bsp::ErrorCode r_ping2 = bsp::ErrorCode::ERROR_TimeOut;
    uint8_t ping2_ok = 0;
    uint16_t rx2_max = 0;

    for (uint8_t i = 0; i < 5; ++i)
    {
        r_ping2 = g_yaw.Ping(mi2);

        if (g_yaw.RxByteCount() > rx2_max) { rx2_max = g_yaw.RxByteCount(); }

        if (r_ping2 == bsp::ErrorCode::OK) { ping2_ok = i + 1; break; }
        HAL_Delay(60);
    }

    g_oled.OLED_ShowString(0, 48, "M2", kFont);
    ShowResult(32, 48, r_ping2);

    bsp::ErrorCode r_mot2 = bsp::ErrorCode::ERROR_TimeOut;

    if (r_ping2 == bsp::ErrorCode::OK)
    {
        for (uint8_t i = 0; i < 3; ++i)
        {
            r_mot2 = g_yaw.Init();
            if (r_mot2 == bsp::ErrorCode::OK) { break; }
            HAL_Delay(40);
        }
    }

    ShowResult(64, 48, r_mot2);
    g_oled.OLED_Update();

    (void)ping1_ok;
    (void)ping2_ok;

    /* 诊断屏：把收到的**字节内容**也显示出来，用来分辨
         A) 回声     → 显示 001 058 107（就是我们发的 01 3A 6B）
         B) 截断应答 → 显示 001 058 000（最后一个 6B 丢了）
         C) 真应答   → 显示 001 058 xxx 107（4 字节，能解析）           */
    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "RX", kFont);
    g_oled.OLED_ShowNum(24, 0, rx1_max, 3, kFont);
    g_oled.OLED_ShowNum(72, 0, rx2_max, 3, kFont);

    /* M1（pitch）收到的前 3 字节 */
    g_oled.OLED_ShowString(0, 16, "1", kFont);
    g_oled.OLED_ShowNum(16,  16, g_pitch.DbFrameByte(0), 3, kFont);
    g_oled.OLED_ShowNum(48,  16, g_pitch.DbFrameByte(1), 3, kFont);
    g_oled.OLED_ShowNum(80,  16, g_pitch.DbFrameByte(2), 3, kFont);

    /* M2（yaw）收到的前 3 字节 */
    g_oled.OLED_ShowString(0, 32, "2", kFont);
    g_oled.OLED_ShowNum(16,  32, g_yaw.DbFrameByte(0), 3, kFont);
    g_oled.OLED_ShowNum(48,  32, g_yaw.DbFrameByte(1), 3, kFont);
    g_oled.OLED_ShowNum(80,  32, g_yaw.DbFrameByte(2), 3, kFont);

    g_oled.OLED_ShowString(0, 48, "1=058=echo", kFont);

    g_oled.OLED_Update();
    HAL_Delay(6000);

    /* ---------- IMU 零偏校准 ---------- */
    if (r_imu == bsp::ErrorCode::OK)
    {
        (void)g_imu.Calibrate(500);
    }

    /* ---------- 运动测试：各转一小段，然后【急停 + 断使能】 ---------- */
    /* ---------- 控制环启动 ----------
       三个前提都满足才上力矩：
         IMU 初始化成功（有姿态反馈）
         两个电机握手 + 初始化都成功（能接收速度命令）
       任何一项失败 → 保持失能（松轴），避免盲目上电 */
    const bool all_ready = (r_imu     == bsp::ErrorCode::OK) &&
                           (r_mot1    == bsp::ErrorCode::OK) &&   /* pitch */
                           (r_mot2    == bsp::ErrorCode::OK);    /* yaw   */

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "GIMBAL", kFont);
    g_oled.OLED_ShowString(0, 16, all_ready ? "ARMED" : "SAFE (off)", kFont);
    g_oled.OLED_Update();

    if (all_ready)
    {
        /* 软限位（按机械行程给，先保守） */
        g_ctrl.SetLimits(-120.0f, 120.0f, -45.0f, 45.0f);

        /* 前馈初值：先全关（0），避免未标定的补偿反而引入抖动。
           调好基本 PD 之后用蓝牙命令逐项打开：
             G <rpm>            重力前馈
             D <gain> <alpha>   扰动观测器 */
        g_ctrl.SetGravityFf(0.0f, 1.0f);
        g_ctrl.SetDob(0.0f, 0.05f);

        /* 注意：Enable(true) 会把目标对齐到【当前姿态】，
           这样上力矩的瞬间不会往老目标猛拉。
           要回零请在使能之后发蓝牙命令 H。 */
        g_ctrl.SetTarget(0.0f, 0.0f);
        g_ctrl.Enable(true);

        g_comm.Boot();
    }

    HAL_Delay(1500);
}

extern "C" void App_Start(void)
{
    osThreadCreate(osThread(displayTask), NULL);
    osThreadCreate(osThread(ctrlTask),    NULL);
    osThreadCreate(osThread(commTask),    NULL);
    osThreadCreate(osThread(safetyTask),  NULL);
}

extern "C" void App_Loop(void)
{
    g_disp.Step();
}
