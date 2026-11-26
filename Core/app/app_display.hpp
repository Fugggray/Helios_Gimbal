#pragma once

#include <stdint.h>

#include "error.hpp"
#include "OLED.hpp"
#include "MPU6050.hpp"
#include "algro.hpp"

namespace app
{

class AppDisplay
{
public:
    AppDisplay(module::Oled& oled, module::MPU6050& imu, module::Algro& algro);

    bsp::ErrorCode Init();

    void Step();

private:
    void RenderAcc();
    void RenderGyro();
    void RenderAttitude();
    void RenderRaw();
    void RenderStatusBar();

    void ShowAxis(int16_t x, int16_t y, const char* label,
                  float v, uint8_t int_len, uint8_t frac_len);

    module::Oled&    oled_;
    module::MPU6050& imu_;
    module::Algro&   algro_;

    uint8_t  page_          = 0;
    uint32_t last_render_ms_ = 0;
    uint32_t last_MpuAlgro_ms = 0;
    uint32_t last_switch_ms_ = 0;
    uint32_t frame_cnt_      = 0;
};

}
