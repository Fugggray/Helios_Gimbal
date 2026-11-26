#include "app_display.hpp"

#include "stm32f1xx_hal.h"

namespace app
{

namespace
{
constexpr uint32_t kPeriodMs     = 100;
constexpr uint32_t kPageSwitchMs = 4000;
constexpr uint8_t  kFont         = 16;
constexpr uint8_t  kCharW        = 8;
constexpr uint32_t kMpuPeriodMs  = 5;
}

AppDisplay::AppDisplay(module::Oled& oled, module::MPU6050& imu, module::Algro& algro)
    : oled_(oled), imu_(imu), algro_(algro)
{
}

bsp::ErrorCode AppDisplay::Init()
{
    oled_.OLED_Clear();
    oled_.OLED_ShowString(0,  0, "Gimbal", kFont);
    oled_.OLED_ShowString(0, 16, "Helios27", kFont);
    oled_.OLED_ShowString(0, 32, imu_.IsReady() ? "IMU OK" : "IMU ERR", kFont);   
    oled_.OLED_Update();

    last_MpuAlgro_ms = HAL_GetTick();
    last_render_ms_ = HAL_GetTick();
    last_switch_ms_ = last_render_ms_;
    return bsp::ErrorCode::OK; 
}   
void AppDisplay::Step()
{
    const uint32_t now = HAL_GetTick();

    if ((now - last_MpuAlgro_ms) >= kMpuPeriodMs)
    {
        last_MpuAlgro_ms = now;

        if (imu_.Update() == bsp::ErrorCode::OK)
        {
            algro_.Update(imu_.GetSample());
        }
    }

    if((now - last_render_ms_) < kPeriodMs)
    {
        return;
    }
    last_render_ms_ = now;

    if ((now - last_switch_ms_) >= kPageSwitchMs)
    {
        last_switch_ms_ = now;
        page_ = (uint8_t)((page_ + 1) % 4);
    }

    oled_.OLED_Clear();

    switch (page_)
    {
    case 0:  RenderAcc();      break;
    case 1:  RenderGyro();     break;
    case 2:  RenderAttitude(); break;
    default: RenderRaw();      break;
    }

    RenderStatusBar();
    oled_.OLED_Update();

    ++frame_cnt_;
}

void AppDisplay::ShowAxis(int16_t x, int16_t y, const char* label,
                          float v, uint8_t int_len, uint8_t frac_len)
{
    oled_.OLED_ShowString(x, y, label, kFont);
    oled_.OLED_ShowFloatNum((int16_t)(x + 2 * kCharW), y, v, int_len, frac_len, kFont);
}

void AppDisplay::RenderAcc()
{
    const module::PhyData& s = imu_.GetSample();

    ShowAxis(0,   0, "AX", s.acc_g[0], 1, 3);
    ShowAxis(64,  0, "AY", s.acc_g[1], 1, 3);
    ShowAxis(0,  16, "AZ", s.acc_g[2], 1, 3);

    oled_.OLED_ShowString(64, 16, "T", kFont);
    oled_.OLED_ShowFloatNum(80, 16, s.temp_c, 2, 1, kFont);
}

void AppDisplay::RenderGyro()
{
    const module::PhyData& s = imu_.GetSample();

    ShowAxis(0,   0, "GX", s.gyro_dps[0], 3, 1);
    ShowAxis(64,  0, "GY", s.gyro_dps[1], 3, 1);
    ShowAxis(0,  16, "GZ", s.gyro_dps[2], 3, 1);
}

void AppDisplay::RenderAttitude()
{
    const module::Attitude a = algro_.GetAttitude();

    ShowAxis(0,   0, "R", a.roll,  3, 1);
    ShowAxis(64,  0, "P", a.pitch, 3, 1);
    ShowAxis(0,  16, "Y", a.yaw,   3, 1);
}

void AppDisplay::RenderRaw()
{
    uint8_t pwr = 0;
    uint8_t cfg = 0;
    uint8_t who = 0;

    imu_.ReadReg8(0x6B, pwr);
    imu_.ReadReg8(0x1C, cfg);
    imu_.ReadReg8(0x75, who);

    oled_.OLED_ShowString(0, 0, "6B", kFont);
    oled_.OLED_ShowNum(24, 0, pwr, 3, kFont);

    oled_.OLED_ShowString(0, 16, "1C", kFont);
    oled_.OLED_ShowNum(24, 16, cfg, 3, kFont);

    oled_.OLED_ShowString(0, 32, "75", kFont);
    oled_.OLED_ShowNum(24, 32, who, 3, kFont);

    oled_.OLED_ShowString(64, 0, "N", kFont);
    oled_.OLED_ShowNum(80, 0, frame_cnt_ % 100000, 5, kFont);

    oled_.OLED_ShowString(64, 16, "E", kFont);
    oled_.OLED_ShowNum(80, 16, imu_.ErrorCount() % 1000, 3, kFont);

    oled_.OLED_ShowString(64, 32, "R", kFont);
    oled_.OLED_ShowNum(80, 32, imu_.IsReady() ? 1 : 0, 1, kFont);
}

void AppDisplay::RenderStatusBar()
{
    oled_.OLED_ShowString(0, 48, imu_.IsReady() ? "OK " : "ERR", kFont);
    oled_.OLED_ShowNum(32, 48, (uint32_t)(page_ + 1), 1, kFont);
    oled_.OLED_ShowString(48, 48, "/4", kFont);
    oled_.OLED_ShowNum(96, 48, imu_.ErrorCount() % 1000, 3, kFont);
}

}
