#include "app_comm.hpp"

#include <math.h>

/* ============================================================================
 *  这里刻意不使用 printf / sscanf：
 *    - newlib 的浮点格式化会把几 KB 的代码拉进固件（64KB Flash 很紧张）
 *    - 手写解析/格式化只要几十行，占用极小、行为可控
 * ========================================================================== */

namespace
{
/* 从字符串里解析一个十进制浮点数（支持正负号和小数点） */
float ParseF(const char*& p)
{
    while (*p == ' ' || *p == '\t') { ++p; }

    bool neg = false;

    if (*p == '-')      { neg = true; ++p; }
    else if (*p == '+') { ++p; }

    float v = 0.0f;

    while (*p >= '0' && *p <= '9')
    {
        v = v * 10.0f + (float)(*p - '0');
        ++p;
    }

    if (*p == '.')
    {
        ++p;
        float scale = 0.1f;

        while (*p >= '0' && *p <= '9')
        {
            v += (float)(*p - '0') * scale;
            scale *= 0.1f;
            ++p;
        }
    }

    return neg ? -v : v;
}

/* 追加一个整数 */
void AppendInt(char*& dst, int32_t v, uint8_t min_digits)
{
    char tmp[12];
    uint8_t n = 0;
    bool neg = (v < 0);

    uint32_t u = neg ? (uint32_t)(-v) : (uint32_t)v;

    do
    {
        tmp[n++] = (char)('0' + (u % 10u));
        u /= 10u;
    } while (u != 0u && n < sizeof(tmp));

    while (n < min_digits && n < sizeof(tmp))
    {
        tmp[n++] = '0';
    }

    if (neg) { *dst++ = '-'; }

    while (n > 0)
    {
        *dst++ = tmp[--n];
    }
}

/* 追加一个保留 1 位小数的浮点数 */
void AppendF1(char*& dst, float v)
{
    if (v != v) { v = 0.0f; }               /* NaN 保护 */

    int32_t q = (int32_t)(v * 10.0f + ((v >= 0.0f) ? 0.5f : -0.5f));
    bool neg = (q < 0);
    if (neg) { q = -q; }

    if (neg) { *dst++ = '-'; }

    AppendInt(dst, q / 10, 1);
    *dst++ = '.';
    AppendInt(dst, q % 10, 1);
}

uint16_t StrLen(const char* s)
{
    uint16_t n = 0;
    while (s[n] != '\0') { ++n; }
    return n;
}
}

namespace app
{

AppComm::AppComm(bsp::USART& uart, AppControl& ctrl, module::Algro& algro)
    : uart_(uart), ctrl_(ctrl), algro_(algro)
{
    line_[0] = '\0';
}

void AppComm::Reply(const char* s)
{
    if (s == nullptr) { return; }

    (void)uart_.SendRaw(reinterpret_cast<const uint8_t*>(s), StrLen(s));
}

void AppComm::Boot()
{
    Reply("HELIOS GIMBAL\r\n");
    Reply("? for status\r\n");
}

/* ============================ 收字节 / 拼行 ============================ */

void AppComm::Step()
{
    uint8_t tmp[16];
    const uint16_t n = uart_.PollRaw(tmp, sizeof(tmp));

    for (uint16_t i = 0; i < n; ++i)
    {
        const char c = (char)tmp[i];

        if (c == '\n' || c == '\r')
        {
            if (len_ > 0u)
            {
                line_[len_] = '\0';

                if (ovf_) { Reply("ERR long\r\n"); }
                else      { HandleLine(); }

                len_ = 0u;
                ovf_ = false;
            }
        }
        else if (c == '\b' || c == 0x7F)        /* 退格/删除 */
        {
            if (len_ > 0u) { --len_; }
        }
        else if (len_ < (sizeof(line_) - 1u))
        {
            line_[len_++] = c;
        }
        else
        {
            ovf_ = true;                        /* 超长，丢弃整行 */
        }
    }
}

/* ============================ 命令解析 ============================ */

void AppComm::HandleLine()
{
    const char* p = line_;

    while (*p == ' ') { ++p; }

    char cmd = *p;

    if (cmd >= 'a' && cmd <= 'z') { cmd = (char)(cmd - 'a' + 'A'); }
    if (cmd == '\0') { return; }

    ++p;

    switch (cmd)
    {
    case 'Y':
        ctrl_.SetTarget(ParseF(p), ctrl_.TargetPitch());
        Reply("OK Y\r\n");
        break;

    case 'P':
        ctrl_.SetTarget(ctrl_.TargetYaw(), ParseF(p));
        Reply("OK P\r\n");
        break;

    case 'A':                                   /* 就地对齐 */
    {
        const module::Attitude a = algro_.GetAttitude();
        ctrl_.SetTarget(a.yaw, a.pitch);
        Reply("OK A\r\n");
        break;
    }

    case 'H':                                   /* 回中 */
        ctrl_.SetTarget(0.0f, 0.0f);
        Reply("OK H\r\n");
        break;

    case 'E':                                   /* 使能 */
        ctrl_.Enable(true);
        Reply("ARMED\r\n");
        break;

    case 'Z':                                   /* 停车 + 松轴 */
        ctrl_.Enable(false);
        Reply("SAFE\r\n");
        break;

    case 'G':                                   /* 重力前馈 */
        ctrl_.SetGravityFf(ParseF(p), 1.0f);
        Reply("OK G\r\n");
        break;

    case 'D':                                   /* 扰动观测器 */
    {
        const float g  = ParseF(p);
        const float al = ParseF(p);
        ctrl_.SetDob(g, al);
        Reply("OK D\r\n");
        break;
    }

    case 'R':                                   /* 目标角速度前馈 */
    {
        const float r = ParseF(p);
        ctrl_.SetTargetRate(r, r);
        Reply("OK R\r\n");
        break;
    }

    case 'L':                                   /* 软限位 */
    {
        const float y0 = ParseF(p);
        const float y1 = ParseF(p);
        const float p0 = ParseF(p);
        const float p1 = ParseF(p);
        ctrl_.SetLimits(y0, y1, p0, p1);
        Reply("OK L\r\n");
        break;
    }

    case '?':
        SendStatus();
        break;

    default:
        Reply("ERR cmd\r\n");
        break;
    }
}

/* ============================ 状态上报 ============================ */

void AppComm::SendStatus()
{
    char  buf[80];
    char* d = buf;

    *d++ = 'S';
    *d++ = ' ';

    *d++ = 'Y';
    AppendF1(d, algro_.GetAttitude().yaw);

    *d++ = ' ';
    *d++ = 'P';
    AppendF1(d, algro_.GetAttitude().pitch);

    *d++ = ' ';
    *d++ = 'y';                                  /* 目标 yaw */
    AppendF1(d, ctrl_.TargetYaw());

    *d++ = ' ';
    *d++ = 'p';                                  /* 目标 pitch */
    AppendF1(d, ctrl_.TargetPitch());

    *d++ = ' ';
    *d++ = 'c';                                  /* 当前输出 */
    AppendF1(d, ctrl_.YawCmd());

    *d++ = ' ';
    *d++ = 'd';
    AppendF1(d, ctrl_.PitchCmd());

    *d++ = ' ';
    *d++ = 'e';                                  /* 使能 */
    *d++ = ctrl_.Enabled() ? '1' : '0';

    *d++ = '\r';
    *d++ = '\n';
    *d   = '\0';

    Reply(buf);
}

}
