#pragma once

#include <stdint.h>
#include "motor.hpp"
#include "OLED.hpp"
#include "MPU6050.hpp"
#include "algro.hpp"

namespace app
{
    /* ============================================================================
     *  二轴云台控制环（位置环 PD + 三种前馈）
     *
     *     u = Kp·e − Kd·ω  +  ω_ff/6  +  G·cos(pitch)  +  K_dob·d̂
     *         └── 反馈 ──┘  └目标速度┘  └──重力前馈──┘  └─扰动观测─┘
     *
     *  输出单位是 RPM（速度指令），由电机内部的速度环/电流环执行。
     * ========================================================================== */
    class AppControl
    {
       private:
        float Clamp(float v, float lim) const;

        module::Algro& algro_;
        module::Motor& yaw_;
        module::Motor& pitch_;

        float tgt_yaw_   = 0.0f;    /* 目标角（用户设定，含软限位夹紧） */
        float tgt_pitch_ = 0.0f;
        float app_yaw_   = 0.0f;    /* 目标平滑后的值（变化率限制） */
        float app_pitch_ = 0.0f;
        float cmd_yaw_   = 0.0f;    /* 上一拍输出（DOB 要用） */
        float cmd_pitch_ = 0.0f;
        bool  enabled_   = false;

        /* ---- 前馈参数 ---- */
        float grav_ff_    = 0.0f;   /* 重力前馈系数（RPM），0 = 关闭 */
        float grav_sign_  = 1.0f;   /* 重力补偿方向 */
        float dob_alpha_  = 0.05f;  /* 扰动观测器低通 */
        float dob_gain_   = 0.0f;   /* 扰动补偿强度，0 = 关闭 */
        float dob_yaw_    = 0.0f;   /* 扰动估计 */
        float dob_pitch_  = 0.0f;
        float rate_yaw_   = 0.0f;   /* 目标角速度（°/s），跟随模式用 */
        float rate_pitch_ = 0.0f;

        /* ---- 软限位（度） ---- */
        float lim_yaw_min_   = -180.0f;
        float lim_yaw_max_   =  180.0f;
        float lim_pitch_min_ =  -90.0f;
        float lim_pitch_max_ =   90.0f;

       public:
        AppControl(module::Algro& algro_, module::Motor& yaw_, module::Motor& pitch_);

        void Step(uint32_t now_ms);
        void Enable(bool on);
        bool Enabled() const;

        /* ---- 目标 ---- */
        void  SetTarget(float yaw_deg, float pitch_deg);
        void  JogTarget(float dyaw, float dpitch);          /* 相对转动 */
        void  SetTargetRate(float yaw_dps, float pitch_dps);/* 目标角速度前馈 */
        void  SetLimits(float yaw_min, float yaw_max, float pitch_min, float pitch_max);
        float TargetYaw()   const { return tgt_yaw_; }
        float TargetPitch() const { return tgt_pitch_; }

        /* ---- 前馈配置 ---- */
        void SetGravityFf(float rpm, float sign);
        void SetDob(float gain, float alpha);
        float DobYaw()   const { return dob_yaw_; }
        float DobPitch() const { return dob_pitch_; }

        /* ---- 观测 ---- */
        float YawCmd()   const;
        float PitchCmd() const;
    };
}
