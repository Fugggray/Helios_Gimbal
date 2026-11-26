#include "main.h"

#include "cmsis_os.h"

#include "I2C.hpp"
#include "MPU6050.hpp"
#include "OLED.hpp"
#include "algro.hpp"
#include "app_display.hpp"

extern "C"
{
extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;
}

namespace
{

bsp::I2C g_i2c_imu(&hi2c2, 0x68);
bsp::I2C g_i2c_oled(&hi2c1, 0x3C);

module::MPU6050 g_imu(g_i2c_imu);
module::Oled    g_oled(g_i2c_oled);
module::Algro   g_algro;

app::AppDisplay g_disp(g_oled, g_imu, g_algro);

constexpr uint8_t  kFont          = 16;

void ShowResult(int16_t x, int16_t y, bsp::ErrorCode code)
{
    g_oled.OLED_ShowString(x, y, (code == bsp::ErrorCode::OK) ? "OK" : "ER", kFont);
}

uint8_t ScanBus(I2C_HandleTypeDef* h, uint8_t* out, uint8_t max_n)
{
    uint8_t n = 0;

    for (uint16_t a = 0x08; a < 0x78 && n < max_n; ++a)
    {
        if (HAL_I2C_IsDeviceReady(h, (uint16_t)(a << 1), 2, 5) == HAL_OK)
        {
            out[n++] = (uint8_t)a;
        }
    }
    return n;
}

void ShowScan(int16_t y, const char* name, I2C_HandleTypeDef* h)
{
    uint8_t found[3] = {0, 0, 0};
    const uint8_t n = ScanBus(h, found, 3);

    g_oled.OLED_ShowString(0, y, name, kFont);

    for (uint8_t i = 0; i < n; ++i)
    {
        g_oled.OLED_ShowNum((int16_t)(24 + i * 32), y, found[i], 3, kFont);
    }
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
volatile uint32_t g_ctrl_cnt   = 0;
volatile uint32_t g_safety_cnt = 0;
volatile uint32_t g_comm_cnt   = 0;

void App_Control_Task(void const* argument)
{
    (void)argument;
    TickType_t last = osKernelSysTick();

    for (;;)
    {
        // TODO: imu_.Update / PID / motor.SetVel

        ++g_ctrl_cnt;

        last += pdMS_TO_TICKS(5);
        osDelayUntil(&last, 5);
    }
}

void App_Comm_Task(void const* argument)
{
    (void)argument;

    for (;;)
    {
        // TODO: bt.ReadLine / 解析

        ++g_comm_cnt;
        osDelay(10);
    }
}

void App_Safety_Task(void const* argument)
{
    (void)argument;

    for (;;)
    {
        // TODO: 超时 / 故障检查

        ++g_safety_cnt;
        osDelay(20);
    }
}

}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wwrite-strings"
osThreadDef(displayTask, App_Display_Task, osPriorityLow, 0, 256);
#pragma GCC diagnostic pop

extern "C" void App_Init(void)
{
    bsp::ErrorCode r_oled = g_oled.Init();

    g_oled.OLED_Clear();
    g_oled.OLED_ShowString(0, 0, "OLED", kFont);
    ShowResult(64, 0, r_oled);
    g_oled.OLED_Update();

    ShowScan(16, "L1", &hi2c1);
    ShowScan(32, "L2", &hi2c2);

    g_oled.OLED_Update();
    HAL_Delay(5000);

    bsp::ErrorCode r_imu = g_imu.Init();

    g_oled.OLED_ShowString(0, 0, "IMU", kFont);
    ShowResult(64, 0, r_imu);
    g_oled.OLED_Update();

    if (r_imu == bsp::ErrorCode::OK)
    {
        bsp::ErrorCode r_cal = g_imu.Calibrate(500);

        g_oled.OLED_ShowString(0, 0, "CAL", kFont);
        ShowResult(64, 0, r_cal);
        g_oled.OLED_Update();
    }

    HAL_Delay(1000);

    g_disp.Init();
}

extern "C" void App_Start(void)
{
    osThreadCreate(osThread(displayTask), NULL);
}

extern "C" void App_Loop(void)
{
    g_disp.Step();
}
