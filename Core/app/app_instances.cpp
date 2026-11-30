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
    GPIO_InitTypeDef gi = {0};
    gi.Mode  = GPIO_MODE_OUTPUT_OD;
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

#if MOTOR_DIAG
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

                    
                    if (n < 4) { tmp[n++] = b; }
                }
            }

          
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
  

    const bsp::ErrorCode r_imu = g_imu.Init();

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 16, "IMU ", kFont);
    ShowResult(64, 16, r_imu);
    g_oled.OLED_Update();

#if MOTOR_DIAG
    DiagLine(8000);
    (void)DiagScanBaud();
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
     
        g_ctrl.SetLimits(-120.0f, 120.0f, -45.0f, 45.0f);

        
        g_ctrl.SetGravityFf(0.0f, 1.0f);
        g_ctrl.SetDob(0.0f, 0.05f);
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
