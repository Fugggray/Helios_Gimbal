#pragma once

#include <stdint.h>
#include "motor.hpp"
#include "error.hpp"
#include "OLED.hpp"
#include "MPU6050.hpp"
#include "algro.hpp"

namespace app
{
    class AppControl
    {
       private:
        float Clamp(float v, float lim) const;
        module::Algro& algro_;
        module::Motor& yaw_;
        module::Motor& pitch_;
        float tgt_yaw_   = 0.0f;
        float tgt_pitch_ = 0.0f;
        float cmd_yaw_   = 0.0f;
        float cmd_pitch_ = 0.0f;
        bool  enabled_   = false;
       public:
        AppControl(module::Algro& algro_, module::Motor& yaw_, module::Motor& pitch_);
        void Step(uint32_t now_ms);
        void Enable(bool on);
        bool Enabled() const;
        void  SetTarget(float yaw_deg, float pitch_deg);
        float YawCmd()   const;                      // 给显示/调试看
        float PitchCmd() const;


    };
}