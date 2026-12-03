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

#include "app_diag.hpp"

extern "C"
{
extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart1;      
extern UART_HandleTypeDef huart2;      
extern UART_HandleTypeDef huart3;     
}

namespace
{


bsp::I2C g_i2c_imu(&hi2c1, 0x68);
bsp::I2C g_i2c_oled(&hi2c1, 0x3C);


module::MPU6050 g_imu(g_i2c_imu);
module::Oled    g_oled(g_i2c_oled);
module::Algro   g_algro;


static uint8_t g_pitch_rx_buf[64];
static uint8_t g_yaw_rx_buf[64];

bsp::USART g_pitch_uart(&huart1, g_pitch_rx_buf, sizeof(g_pitch_rx_buf));
bsp::USART g_yaw_uart  (&huart2, g_yaw_rx_buf,   sizeof(g_yaw_rx_buf));


module::Motor g_pitch(g_pitch_uart, {0x01, 3200, 100, 10, 200});
module::Motor g_yaw  (g_yaw_uart,   {0x01, 3200, 100, 10, 200});

static uint8_t g_bt_rx_buf[64];
bsp::USART     g_bt_uart(&huart3, g_bt_rx_buf, sizeof(g_bt_rx_buf));


app::AppControl g_ctrl(g_algro, g_yaw, g_pitch);
app::AppComm    g_comm(g_bt_uart, g_ctrl, g_algro);

app::AppDisplay g_disp(g_oled, g_imu, g_algro);

constexpr uint8_t  kFont = 16;
constexpr uint32_t kBaud = 115200u;

void ShowResult(int16_t x, int16_t y, bsp::ErrorCode code)
{
    g_oled.OLED_ShowString(x, y, (code == bsp::ErrorCode::OK) ? "OK" : "ER", kFont);
}


void RawSetup(UART_HandleTypeDef* h)
{
    const uint32_t pclk = (h->Instance == USART1) ? HAL_RCC_GetPCLK2Freq()  : HAL_RCC_GetPCLK1Freq();

    USART_TypeDef* const u = h->Instance;

    u->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);
    u->BRR  = (uint16_t)((pclk + kBaud / 2u) / kBaud);
}

void I2C1_BusRecover()
{
    GPIO_InitTypeDef gi{};      /* C++ 值初始化，等价于全 0，且不会触发缺字段警告 */
    gi.Mode  = GPIO_MODE_OUTPUT_OD;
    gi.Pull  = GPIO_NOPULL;          /* 输出模式下 HAL 忽略此字段，显式写上以消警告 */
    gi.Speed = GPIO_SPEED_FREQ_HIGH;

    gi.Pin = GPIO_PIN_6;                     
    HAL_GPIO_Init(GPIOB, &gi);
    gi.Pin = GPIO_PIN_7;                       
    HAL_GPIO_Init(GPIOB, &gi);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

    for (uint8_t i = 0; i < 9; ++i)            
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);

   
    HAL_I2C_DeInit(&hi2c1);
    HAL_I2C_Init(&hi2c1);
}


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
        g_pitch.Pump();               
        g_yaw.Pump();

        const uint32_t now = HAL_GetTick();
        g_ctrl.Step(HAL_GetTick());             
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
    
    I2C1_BusRecover();

    
    const bsp::ErrorCode r_oled = g_oled.Init();

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "OLED", kFont);
    ShowResult(64, 0, r_oled);
    g_oled.OLED_Update();

#if (DIAG_LEVEL >= 1)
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
#endif
  

    const bsp::ErrorCode r_imu = g_imu.Init();

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 16, "IMU ", kFont);
    ShowResult(64, 16, r_imu);
    g_oled.OLED_Update();

#if (DIAG_LEVEL >= 2)
    DiagLine(g_oled, 2500u);          
    (void)DiagScanBaud(g_oled, 2500u);
#endif

    RawSetup(&huart1);      /* pitch */
    RawSetup(&huart2);      /* yaw   */

   
    {
        USART_TypeDef* const u = huart3.Instance;

        u->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);

        const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();   /* USART3 挂 APB1 */
        u->BRR = (uint16_t)((pclk1 + 9600u / 2u) / 9600u);
    }

   
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    HAL_NVIC_DisableIRQ(USART3_IRQn);

   
    g_pitch.Enable(true);
    g_yaw.Enable(true);
    HAL_Delay(150);

  
    module::MotorInfo mi1{};
    bsp::ErrorCode r_ping1 = bsp::ErrorCode::ERROR_TimeOut;
   uint16_t rx1_max = 0;

    for (uint8_t i = 0; i < 5; ++i)
    {
        r_ping1 = g_pitch.Ping(mi1);

        if (g_pitch.RxByteCount() > rx1_max) { rx1_max = g_pitch.RxByteCount(); }

        if (r_ping1 == bsp::ErrorCode::OK) { break; }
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

   
    module::MotorInfo mi2{};
    bsp::ErrorCode r_ping2 = bsp::ErrorCode::ERROR_TimeOut;
   uint16_t rx2_max = 0;

    for (uint8_t i = 0; i < 5; ++i)
    {
        r_ping2 = g_yaw.Ping(mi2);

        if (g_yaw.RxByteCount() > rx2_max) { rx2_max = g_yaw.RxByteCount(); }

        if (r_ping2 == bsp::ErrorCode::OK) { break; }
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

  
#if (DIAG_LEVEL >= 1)
    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "RX", kFont);
    g_oled.OLED_ShowNum(24, 0, rx1_max, 3, kFont);
    g_oled.OLED_ShowNum(72, 0, rx2_max, 3, kFont);

    
    g_oled.OLED_ShowString(0, 16, "1", kFont);
    g_oled.OLED_ShowNum(16,  16, g_pitch.DbFrameByte(0), 3, kFont);
    g_oled.OLED_ShowNum(48,  16, g_pitch.DbFrameByte(1), 3, kFont);
    g_oled.OLED_ShowNum(80,  16, g_pitch.DbFrameByte(2), 3, kFont);

   
    g_oled.OLED_ShowString(0, 32, "2", kFont);
    g_oled.OLED_ShowNum(16,  32, g_yaw.DbFrameByte(0), 3, kFont);
    g_oled.OLED_ShowNum(48,  32, g_yaw.DbFrameByte(1), 3, kFont);
    g_oled.OLED_ShowNum(80,  32, g_yaw.DbFrameByte(2), 3, kFont);

    g_oled.OLED_ShowString(0, 48, "1=058=echo", kFont);

    g_oled.OLED_Update();
    HAL_Delay(6000);
#endif

    if (r_imu == bsp::ErrorCode::OK)
    {
        (void)g_imu.Calibrate(500);
    }

   
       
    const bool all_ready = (r_imu     == bsp::ErrorCode::OK) &&(r_mot1    == bsp::ErrorCode::OK) &&   /* pitch */(r_mot2    == bsp::ErrorCode::OK);    /* yaw   */

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "GIMBAL", kFont);
    g_oled.OLED_ShowString(0, 16, all_ready ? "ARMED" : "SAFE (off)", kFont);
    g_oled.OLED_Update();

    if (all_ready)
    {
        /* 软限位（按机械行程给，先保守） */
        g_ctrl.SetLimits(-120.0f, 120.0f, -45.0f, 45.0f);

        /* 前馈系数：0 = 关闭。调好基本 PD 之后再用蓝牙命令逐项打开：
             G <rpm>            重力前馈
             D <gain> <alpha>   扰动观测器 */
        g_ctrl.SetGravityFf(0.0f, 1.0f);
        g_ctrl.SetDob(0.0f, 0.05f);

        /* Enable(true) 内部会把目标对齐到【当前姿态】。
           注意此刻 IMU 还没采样过（姿态全是 0），
           所以效果等同于"目标 = 0°" —— 云台上电后会自己转回 0°。
           如果想让它开机后保持原地不动，请在【第一帧 IMU 之后】
           再调一次 SetTarget(当前角)，例如在控制任务里做一次对齐。 */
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
