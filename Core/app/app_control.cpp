#include "app_control.hpp"
#include <math.h>

namespace
{
    constexpr float kMaxRpm   = 3.0f;    
    constexpr float kKpYaw    = 1.0f;
    constexpr float kKdYaw    = 0.0f;
    constexpr float kKpPitch  = 1.0f;
    constexpr float kKdPitch  = 0.0f;
    constexpr float kDeadband = 0.5f;
    constexpr float kErrLimit = 60.0f;
    constexpr float kSignYaw   = +1.0f;
    constexpr float kSignPitch = +1.0f;

    float WrapDeg(float a)
    {
        a = fmodf(a+180.0f, 360.0f);
        if(a < 0.0f){a += 360.0f;}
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
    if(v > lim) {return lim;}
    if(v < -lim) {return -lim;}
    return v;
   }

   void AppControl::SetTarget(float yaw_deg, float pitch_deg)
   {
    tgt_yaw_ = WrapDeg(yaw_deg);
    tgt_pitch_ = WrapDeg(pitch_deg);
   }

   bool  AppControl::Enabled()  const { return enabled_;  }
   float AppControl::YawCmd()   const { return cmd_yaw_;  }
   float AppControl::PitchCmd() const { return cmd_pitch_; }

   void AppControl::Enable(bool on)
   {
    /* 把调用者的请求记到成员里（注意方向：enabled_ = on，
       不是 on = enabled_。后者会把参数的请求丢掉，导致
       使能命令永远走不到 if 分支） */
    enabled_ = on;

    if(on)
    {
        yaw_.Enable(true);
        pitch_.Enable(true);
    }
    else
    {
        yaw_.Stop();
        pitch_.Stop();
        yaw_.Enable(false);
        pitch_.Enable(false);    
        cmd_yaw_   = 0.0f;
        cmd_pitch_ = 0.0f;    
    }
   }

   void AppControl::Step(uint32_t now_ms)
   {
    (void) now_ms;
    if(!enabled_) return;

    const module::Attitude att = algro_.GetAttitude();

    float e_yaw = WrapDeg(tgt_yaw_ - att.yaw);
    if(fabsf(e_yaw) < kDeadband)
    {e_yaw = 0.0f;}

    float u_yaw = 0.0f;
    /* 大误差保护判的是【误差】e_yaw，不是输出 u_yaw
       （u_yaw 此时刚被初始化为 0，拿它判断条件永远成立，保护会失效） */
    if(fabsf(e_yaw) <= kErrLimit)
    {
        u_yaw = kKpYaw * e_yaw                           
              - kKdYaw * algro_.GyroRate(2);             
        u_yaw = Clamp(u_yaw, kMaxRpm);                   
    }
     float e_pitch = WrapDeg(tgt_pitch_ - att.pitch);

    if (fabsf(e_pitch) < kDeadband) { e_pitch = 0.0f; }

    float u_pitch = 0.0f;
    if (fabsf(e_pitch) <= kErrLimit)
    {
        u_pitch = kKpPitch * e_pitch
                - kKdPitch * algro_.GyroRate(1);
        u_pitch = Clamp(u_pitch, kMaxRpm);
    }

    cmd_yaw_   = u_yaw   * kSignYaw;
    cmd_pitch_ = u_pitch * kSignPitch;

    yaw_.SetVel(cmd_yaw_);
    pitch_.SetVel(cmd_pitch_);
   }

}