#include "app_control.hpp"

#include <math.h>          

namespace
{
constexpr float kMaxRpm   = 3.0f;    
constexpr float kKpYaw    = 1.0f;
constexpr float kKdYaw    = 0.03f;
constexpr float kKpPitch  = 1.0f;
constexpr float kKdPitch  = 0.03f;
constexpr float kDeadband = 0.5f;
constexpr float kErrLimit = 60.0f;


constexpr float kTgtRate  = 2.0f;


constexpr float kSignYaw   = +1.0f;
constexpr float kSignPitch = +1.0f;


float WrapDeg(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0.0f) { a += 360.0f; }
    return a - 180.0f;
}
}

namespace app
{

AppControl::AppControl(module::Algro& algro, module::Motor& yaw, module::Motor& pitch)
    : algro_(algro), yaw_(yaw), pitch_(pitch)
{
}

float AppControl::Clamp(float v, float lim) const
{
    if (v >  lim) { return  lim; }
    if (v < -lim) { return -lim; }
    return v;
}



void AppControl::SetTarget(float yaw_deg, float pitch_deg)
{
   
    tgt_yaw_   = WrapDeg(yaw_deg);
    tgt_pitch_ = WrapDeg(pitch_deg);

    if (tgt_yaw_   < lim_yaw_min_)   { tgt_yaw_   = lim_yaw_min_;   }
    if (tgt_yaw_   > lim_yaw_max_)   { tgt_yaw_   = lim_yaw_max_;   }
    if (tgt_pitch_ < lim_pitch_min_) { tgt_pitch_ = lim_pitch_min_; }
    if (tgt_pitch_ > lim_pitch_max_) { tgt_pitch_ = lim_pitch_max_; }
}

void AppControl::JogTarget(float dyaw, float dpitch)
{
    SetTarget(tgt_yaw_ + dyaw, tgt_pitch_ + dpitch);
}

void AppControl::SetTargetRate(float yaw_dps, float pitch_dps)
{
    rate_yaw_   = yaw_dps;
    rate_pitch_ = pitch_dps;
}

void AppControl::SetLimits(float yaw_min, float yaw_max,
 float pitch_min, float pitch_max)
{
    lim_yaw_min_   = yaw_min;
    lim_yaw_max_   = yaw_max;
    lim_pitch_min_ = pitch_min;
    lim_pitch_max_ = pitch_max;

    SetTarget(tgt_yaw_, tgt_pitch_);        
}



void AppControl::SetGravityFf(float rpm, float sign)
{
    grav_ff_   = rpm;
    grav_sign_ = (sign < 0.0f) ? -1.0f : 1.0f;
}

void AppControl::SetDob(float gain, float alpha)
{
    dob_gain_ = gain;

    if (alpha < 0.001f) { alpha = 0.001f; }
    if (alpha > 1.0f)   { alpha = 1.0f;   }

    dob_alpha_ = alpha;
}



void AppControl::Enable(bool on)
{
   
    enabled_ = on;

    if (on)
    {
        yaw_.Enable(true);
        pitch_.Enable(true);

        /* 目标对齐当前姿态，避免上力矩瞬间往老目标猛拉 */
        const module::Attitude a = algro_.GetAttitude();
        tgt_yaw_   = a.yaw;
        tgt_pitch_ = a.pitch;
        app_yaw_   = a.yaw;
        app_pitch_ = a.pitch;
        dob_yaw_   = 0.0f;
        dob_pitch_ = 0.0f;
    }
    else
    {
        yaw_.Stop();
        pitch_.Stop();
        yaw_.Enable(false);
        pitch_.Enable(false);

        cmd_yaw_   = 0.0f;
        cmd_pitch_ = 0.0f;
        dob_yaw_   = 0.0f;
        dob_pitch_ = 0.0f;
    }
}

bool  AppControl::Enabled()  const { return enabled_;  }
float AppControl::YawCmd()   const { return cmd_yaw_;  }
float AppControl::PitchCmd() const { return cmd_pitch_; }



void AppControl::Step(uint32_t now_ms)
{
    (void)now_ms;

    if (!enabled_) { return; }

  
    const module::Attitude att = algro_.GetAttitude();


    app_yaw_   += Clamp(WrapDeg(tgt_yaw_   - app_yaw_),   kTgtRate);
    app_pitch_ += Clamp(WrapDeg(tgt_pitch_ - app_pitch_), kTgtRate);
    app_yaw_    = WrapDeg(app_yaw_);
    app_pitch_  = WrapDeg(app_pitch_);

/* ==================== yaw 轴 ==================== */
    float e_yaw = WrapDeg(app_yaw_ - att.yaw);

    if (fabsf(e_yaw) < kDeadband) { e_yaw = 0.0f; }

    float u_yaw = 0.0f;

    if (fabsf(e_yaw) <= kErrLimit)
    {
        const float w_yaw = algro_.GyroRate(2);      

      
        float raw = kKpYaw * e_yaw - kKdYaw * w_yaw;

      
        raw += rate_yaw_ / 6.0f;                          
        const float w_cmd = cmd_yaw_ / 6.0f;       
        dob_yaw_ += dob_alpha_ * ((w_cmd - w_yaw) - dob_yaw_);
        raw      += dob_gain_ * dob_yaw_;

        u_yaw = Clamp(raw, kMaxRpm);
    }

    /* ==================== pitch 轴 ==================== */
    float e_pitch = WrapDeg(app_pitch_ - att.pitch);

    if (fabsf(e_pitch) < kDeadband) { e_pitch = 0.0f; }

    float u_pitch = 0.0f;

    if (fabsf(e_pitch) <= kErrLimit)
    {
        const float w_pitch = algro_.GyroRate(1);    

        float raw = kKpPitch * e_pitch - kKdPitch * w_pitch;

        raw += rate_pitch_ / 6.0f;

        /* ③ 前馈：重力补偿*/
        if (grav_ff_ != 0.0f)
        {
            const float rad = att.pitch * 3.14159265f / 180.0f;
            raw += grav_sign_ * grav_ff_ * cosf(rad);
        }

        /* ④ 前馈：扰动观测器 */
        const float w_cmd = cmd_pitch_ / 6.0f;
        dob_pitch_ += dob_alpha_ * ((w_cmd - w_pitch) - dob_pitch_);
        raw        += dob_gain_ * dob_pitch_;

        u_pitch = Clamp(raw, kMaxRpm);
    }

    /* ==================== 输出 ====================*/
    cmd_yaw_   = u_yaw   * kSignYaw;
    cmd_pitch_ = u_pitch * kSignPitch;

    yaw_.SetVel(cmd_yaw_);
    pitch_.SetVel(cmd_pitch_);
}

}
