#include "app_control.hpp"

#include <math.h>          /* fabsf / fmodf / cosf */

/* ============================================================================
 *  云台控制参数
 *
 *  单位约定：
 *    Kp      —— 输出 RPM / 角度误差(度)
 *    Kd      —— 输出 RPM / 角速度(度/秒)
 *    kMaxRpm —— RPM
 *    kDeadband / kErrLimit / 软限位 —— 度
 *
 *  注意 RPM 与 °/s 的换算：1 RPM = 360/60 = 6 °/s。
 *  所以 Kd 的有效增益被放大 6 倍，经验范围 Kd ≈ Kp × 0.02 ~ 0.08。
 * ========================================================================== */
namespace
{
constexpr float kMaxRpm   = 3.0f;    /* 输出限幅（先保守，确认方向后再放大到 8~12） */
constexpr float kKpYaw    = 1.0f;
constexpr float kKdYaw    = 0.03f;
constexpr float kKpPitch  = 1.0f;
constexpr float kKdPitch  = 0.03f;
constexpr float kDeadband = 0.5f;
constexpr float kErrLimit = 60.0f;

/* 目标变化率限制：每拍最多变 2°（5ms 一拍 → 400°/s），避免目标突变时猛冲 */
constexpr float kTgtRate  = 2.0f;

/* 方向符号：+1 = SetVel(正数) 会让该轴角度【增大】；实测确定 */
constexpr float kSignYaw   = +1.0f;
constexpr float kSignPitch = +1.0f;

/* 角度归一：折算到 [-180, +180) */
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

/* ============================ 目标管理 ============================ */

void AppControl::SetTarget(float yaw_deg, float pitch_deg)
{
    /* 先归一，再夹到软限位：避免把 270° 当成"远一点的目标"去猛追 */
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

    SetTarget(tgt_yaw_, tgt_pitch_);        /* 立即按新限位夹一次 */
}

/* ============================ 前馈配置 ============================ */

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

/* ============================ 使能 / 失能 ============================ */

void AppControl::Enable(bool on)
{
    /* 方向很重要：enabled_ = on（把请求记下来）。
       写成 on = enabled_ 会把请求丢掉，使能分支永远走不到。 */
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

/* ============================ 控制主循环 ============================ */

void AppControl::Step(uint32_t now_ms)
{
    (void)now_ms;

    if (!enabled_) { return; }

    /* 一拍只取一次姿态，保证 yaw/pitch 来自同一时刻 */
    const module::Attitude att = algro_.GetAttitude();

    /* ---------- 目标平滑（变化率限制）---------- */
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
        const float w_yaw = algro_.GyroRate(2);      /* Z 轴角速度 °/s */

        /* ① 反馈：P + D（D 用陀螺角速度，不用角度微分） */
        float raw = kKpYaw * e_yaw - kKdYaw * w_yaw;

        /* ② 前馈：目标角速度（跟随模式） */
        raw += rate_yaw_ / 6.0f;                     /* °/s → RPM */

        /* ③ 前馈：扰动观测器
               扰动 ≈ 指令角速度 − 实际角速度（经低通）
               实际比指令慢 → 有阻力/重力拖着 → 补偿回去 */
        const float w_cmd = cmd_yaw_ / 6.0f;         /* 上一拍发的 RPM → °/s */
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
        const float w_pitch = algro_.GyroRate(1);    /* Y 轴角速度 °/s */

        float raw = kKpPitch * e_pitch - kKdPitch * w_pitch;

        /* ② 前馈：目标角速度 */
        raw += rate_pitch_ / 6.0f;

        /* ③ 前馈：重力补偿
               重力矩 ∝ cos(pitch)：pitch=0 力臂最大，±90° 时力臂为 0 */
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

    /* ==================== 输出 ====================
       符号乘在【最终输出】上：P 和 D 一起翻转，等价于重定义电机正方向。
       如果乘在误差上，D 项会变成正反馈，必定发散。 */
    cmd_yaw_   = u_yaw   * kSignYaw;
    cmd_pitch_ = u_pitch * kSignPitch;

    yaw_.SetVel(cmd_yaw_);
    pitch_.SetVel(cmd_pitch_);
}

}
