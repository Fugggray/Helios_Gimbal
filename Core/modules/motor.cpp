#include "motor.hpp"
#include<algorithm>
#include<math.h>

namespace
{
    constexpr uint8_t  kChecksum       = 0x6B;

    constexpr uint8_t kStEns     = 0x01;   // 使能
    constexpr uint8_t kStInPos   = 0x02;   // 到位
    constexpr uint8_t kStStall   = 0x04;   // 堵转标志
    constexpr uint8_t kStStallPt = 0x08;   // 堵转保护
    constexpr uint8_t kStLimL    = 0x10;   // 左限位
    constexpr uint8_t kStLimR    = 0x20;   // 右限位
    constexpr uint8_t kStOverCur = 0x80;   // 过流

    // ===== 3B 回零状态位（手册 5.4.4）=====
    // 注意：和上面的 3A 同位置不同含义，不能用同一套掩码！
    constexpr uint8_t kOrgEncRdy = 0x01;   // Enc_Rdy 编码器就绪
    constexpr uint8_t kOrgCalRdy = 0x02;   // Cal_Rdy 校准表就绪
    constexpr uint8_t kOrgBusy   = 0x04;   // Org_SF  正在回零
    constexpr uint8_t kOrgFail   = 0x08;   // Org_CF  回零失败
    constexpr uint8_t kOrgOverT  = 0x10;   // Otp_TF  过热
    constexpr uint8_t kOrgOverC  = 0x20;   // Ocp_TF  过流

    struct ParamSpec { uint8_t code; uint8_t protocol; uint8_t data_len; };
    constexpr ParamSpec kSpec[] = {
    /* Microstep         */ { 0x84, 0x8A, 1 },
    /* ClosedLoopCurrent */ { 0x45, 0x66, 2 },
    /* OpenLoopCurrent   */ { 0x44, 0x33, 2 },
    /* MotorDirection    */ { 0xD4, 0x60, 1 },
    /* MotorType         */ { 0xD7, 0x35, 1 },
    /* PositionWindow    */ { 0xD1, 0x07, 2 },
    /* Heartbeat         */ { 0x68, 0x38, 4 },
};
    constexpr uint16_t kMicrostep   = 16;
    constexpr uint16_t kCloseCur    = 1000;
    constexpr uint16_t kOpenCur     = 1000;
    constexpr uint8_t  kMotorType   = 0x19;   
    constexpr uint16_t kPosWindow   = 8;      
    constexpr uint32_t kHeartbeatMs = 200;
    constexpr uint8_t  kDirection   = 0;
    constexpr uint32_t  kHomingTime   = 10000;      

    module::Motor* g_registry[256] = {nullptr};
    int32_t DagToRaw(int32_t ppr, float dag)
    {
        return static_cast<int32_t>(dag * ppr / 360.0f);
    }
    float RawToDag(uint16_t ppr, int32_t raw)
    {
        return static_cast<float>(raw) * 360.0f / ppr;
    }
}

namespace module
{
   
    
     Motor::Motor(bsp::USART& uart, const MotorConfig& config) : uart_(uart), config_(config)
     {
        g_registry[config_.node_id] = this;
     };
   

     Motor::~Motor()
     {
        if( g_registry[config_.node_id] == this)
        {
             g_registry[config_.node_id] = nullptr;
        }
     }
   

     bsp::ErrorCode Motor::Init()
     {       
        if(Enable(false) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }

        if(SendParam(ParamId::Microstep, 16, true) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
        if(SendParam(ParamId::ClosedLoopCurrent, 1000, true) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
        if(SendParam(ParamId::OpenLoopCurrent, 1000, true) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
        if(SendParam(ParamId::MotorDirection, 1, true) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
        if(SendParam(ParamId::MotorType, 0x19, true) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
         if(SendParam(ParamId::PostionWindow, 8, true) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
         if(SendParam(ParamId::Heartbeat, 0, true) != bsp::ErrorCode::OK)      /* 0 = 关闭心跳保护 */
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }

         if(Enable(true) != bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
        status_ = MotorStatus::idle;
        zeroed_ = false;
        return bsp::ErrorCode::OK;
     }

     bsp::ErrorCode Motor::Enable(bool on)
     {
        if(enabled_ == on)
            {
               return bsp::ErrorCode::OK;
            }
        bsp::ErrorCode result = SendEnable(on);
        if(result != bsp::ErrorCode::OK)
            {
                return  result;
            }
        
        enabled_ = on;
        return bsp::ErrorCode::OK;
     }

    /* 轮询收字节，按 0x6B 帧尾切帧并分发。
       不依赖中断、不加延时——紧循环调用，115200 下每个字节 87us，
       循环一次只要几百 ns，绝对不会漏字节。 */
    void Motor::Pump()
    {
        uint8_t tmp[8];
        const uint16_t n = uart_.PollRaw(tmp, sizeof(tmp));
        dbg_rx_ += n;

        for (uint16_t i = 0; i < n; ++i)
        {
            if (acc_len_ >= sizeof(acc_))
            {
                acc_len_ = 0;                /* 溢出保护 */
            }

            acc_[acc_len_++] = tmp[i];

            if (tmp[i] == kChecksum)         /* 收到帧尾，整帧交给解析 */
            {
                /* 每条串口都是点对点：这条线上来的帧就是本电机的。
                   地址不匹配（且不是广播回应）才丢弃——多电机时各自
                   有独立串口，不能靠全局表按地址分发。 */
                if (acc_len_ >= 2u &&
                    (acc_[0] == config_.node_id || acc_[0] == 0x00u))
                {
                    UpdateFeedback(acc_ + 1, (uint8_t)(acc_len_ - 1), HAL_GetTick());
                }

                acc_len_ = 0;
            }
        }
    }

    bool Motor::WaitFrame(uint32_t timeout_ms)
    {
        const uint32_t st = HAL_GetTick();

        while ((HAL_GetTick() - st) < timeout_ms)
        {
            Pump();                          /* 紧凑轮询，不要加延时 */

            if (rx_flag_ == true)
            {
                rx_flag_ = false;
                return true;
            }
        }
        return false;
    }

     bsp::ErrorCode Motor::ReadHomingStatus(uint8_t& out)
     {
        uint8_t f [3] = {config_.node_id, 0x3B, kChecksum};
        if(SendFrame(f,3) != bsp::ErrorCode::OK)
        {return bsp::ErrorCode::ERROR_HAL_ERROR;}
        if(!WaitFrame(50))
        {return bsp::ErrorCode::ERROR_TimeOut;}
        out = feedback_.homing_status;
        return bsp::ErrorCode::OK;
     }

     bsp::ErrorCode Motor::Home()
     {
        status_ = MotorStatus::homing;
        uint8_t f[5] = {config_.node_id, 0x9A, 0x03, 0x00, kChecksum};
        if(SendFrame(f, 5) != bsp::ErrorCode::OK)
        {return bsp::ErrorCode::ERROR_HAL_ERROR;}

        bool     started = false;              
        uint32_t t       = HAL_GetTick();

        while(HAL_GetTick() - t < kHomingTime)
        {
            uint8_t homing_st = 0;
            if(ReadHomingStatus(homing_st) == bsp::ErrorCode::OK)
            {
                
                if(homing_st & kOrgFail)
                {
                    EnterFault(fault_reason::error);
                    return bsp::ErrorCode::ERROR_HAL_ERROR;
                }

               
                if(homing_st & kOrgBusy)
                {
                    started = true;
                }
              
                else if(started || (HAL_GetTick() - t > 200U))
                {
                    Setzero();
                    status_ = MotorStatus::ready;
                    zeroed_ = true;
                    return bsp::ErrorCode::OK;
                }
            }
            HAL_Delay(5);
        }
        uint8_t abort[4] = {config_.node_id, 0x9C, 0x48, kChecksum};
        SendFrame(abort, 4);
        EnterFault(fault_reason::timeout);
        return bsp::ErrorCode::ERROR_TimeOut;        
     }

     bsp::ErrorCode Motor::Setzero()
     {
        uint8_t f[5] = {config_.node_id, 0x93, 0x88, 0x01, kChecksum};
        zeroed_ = true;
        return SendFrame(f, 5);
     }

     bsp::ErrorCode Motor::SetVel(float target_rpm)
     {
        /* 安全优先：停止指令（速度 0）任何状态下都必须允许发出去，
           否则一旦进入 fault，就再也停不下来了。 */
        const bool stopping = (target_rpm > -0.5f && target_rpm < 0.5f);

        if (!stopping && status_ != MotorStatus::idle && status_ != MotorStatus::ready)
        {return bsp::ErrorCode::ERROR_Busy;}

        if (target_rpm >  config_.max_rpm) target_rpm =  config_.max_rpm;
        if (target_rpm < -config_.max_rpm) target_rpm = -config_.max_rpm;

        uint8_t dir = (target_rpm >= 0) ? 0x00 : 0x01;
        uint16_t v = (uint16_t)((target_rpm >=0)? target_rpm : -target_rpm);

        /* 停止时加速度档位用 0：Emm 固件里 0 = 不用曲线，直接停；
           1~255 数值越大减速越慢（这就是之前 DONE 之后还转好久的原因）。 */
        uint8_t acc = stopping ? 0u : 10u;

        uint8_t f[8] = {config_.node_id, 0xF6, dir, (uint8_t)(v>>8), (uint8_t)(v & 0xFF), acc, 0x00, kChecksum};
        return SendFrame(f, 8);
     }

     bsp::ErrorCode Motor::SendVel(int16_t target_rpm)
    {
    const int32_t max_i = (int32_t)config_.max_rpm;

    int32_t rpm = (int32_t)target_rpm;
    if (rpm >  max_i) rpm =  max_i;
    if (rpm < -max_i) rpm = -max_i;

    const uint8_t  dir = (rpm >= 0) ? 0x00 : 0x01;
    const uint16_t mag = (uint16_t)((rpm >= 0) ? rpm : -rpm);

    /* 速度为 0 时用加速度档位 0（直接停），否则用配置档位 */
    const uint8_t acc = (mag == 0u) ? 0u : config_.accel;

    uint8_t f[8] = {config_.node_id, 0xF6, dir,
                    (uint8_t)(mag >> 8), (uint8_t)(mag & 0xFF),
                    acc, 0x00, kChecksum};

    return SendFrame(f, 8);
    }

     bsp::ErrorCode Motor::SetPos(float deg, uint16_t move_rpm, uint16_t accel)
    {
        if(status_ !=MotorStatus::ready || !zeroed_)
        {return bsp::ErrorCode::ERROR_Busy;}  
        float lim_deg = std::clamp(deg, -180.0f, 180.0f);
        int32_t pulses = (int32_t)(lim_deg * config_.pulses_per_rev / 360.0f);

        uint8_t dir = (pulses >= 0) ? 0x00 : 0x01;
        uint32_t p  = (uint32_t)((pulses >= 0) ? pulses : -pulses);

        uint16_t spd = move_rpm;
        if(spd > config_.max_rpm)
        {spd = config_.max_rpm;}

        uint8_t f[13] = {config_.node_id, 0xFD, dir,
        (uint8_t)(spd >> 8), (uint8_t)(spd & 0xFF),
        (uint8_t)accel,
        (uint8_t)(p >> 24), (uint8_t)(p >> 16), (uint8_t)(p >> 8), (uint8_t)p,
        0x01, 0x00, kChecksum};
            
        return SendFrame(f, 13);      
    }

     bsp::ErrorCode Motor::Stop()
    {   
    uint8_t f[5] = { config_.node_id, 0xFE, 0x98, 0x00, kChecksum };
    return SendFrame(f, 5);
    }

    void Motor::Poll(uint32_t now_ms)
    {
        if((status_ == MotorStatus::ready || status_ == MotorStatus::homing) && (now_ms -last_feedback_ms_) > config_.timeout_ms)
        {
            EnterFault(fault_reason::timeout);
        }
    }

    void Motor::OnUartFrame(const uint8_t* data, uint16_t len)
    {
        if (data == nullptr || len < 3) { return; }

        Motor* m = g_registry[data[0]];
        if (m == nullptr) { return; }

        m->UpdateFeedback(data + 1, (uint8_t)(len - 1), HAL_GetTick());
    }
    void Motor::UpdateFeedback(const uint8_t* d, uint8_t len, uint32_t now)
{
    if (len < 2) return;                   

    const uint8_t code = d[0];             

    /* 校验位必须是 0x6B（电机默认固定校验；若改了校验方式要同步改这里） */
    if (d[len - 1] != kChecksum)
    {
        return;
    }

    last_feedback_ms_ = now;
    feedback_.stamp_ms = now;
    rx_flag_    = true;                    
    if (status_ == MotorStatus::offline)    
        status_ = MotorStatus::idle;

    switch (code)                          
    {
    case 0x3A:                              // 电机状态
        feedback_.status = d[1];
        if (d[1] & kStStallPt) EnterFault(fault_reason::error);
        break;

    case 0x3B:                              // 回零状态
        feedback_.homing_status = d[1];
        break;

    case 0x36: {                            // 实时位置
        int32_t raw = (int32_t)(((uint32_t)d[2] << 24) |
                                ((uint32_t)d[3] << 16) |
                                ((uint32_t)d[4] << 8)  |
                                 (uint32_t)d[5]);
        feedback_.pos_raw = (d[1] == 0x01) ? -raw : raw;
        feedback_.pos_deg = RawToDag(config_.pulses_per_rev, feedback_.pos_raw);
        break;
    }

    case 0x35:{
        const bool negative = (d[1] == 0x01);           
        const uint16_t raw  = (uint16_t)((d[2] << 8) | d[3]);  

        float rpm = (float)raw;            
        if (negative) rpm = -rpm;

        feedback_.vel_rpm = rpm;
        break;               
     }      
            
    }
}
bsp::ErrorCode Motor::SendParam(ParamId id, uint32_t value, bool store)
{
    const ParamSpec& s = kSpec[(uint8_t)id];

    uint8_t f[16]; uint8_t n = 0;
    f[n++] = config_.node_id;
    f[n++] = s.code;
    f[n++] = s.protocol;
    f[n++] = store ? 0x01 : 0x00;
    for (int i = s.data_len - 1; i >= 0; --i) f[n++] = (value >> (8 * i)) & 0xFF;  // 大端
    f[n++] = kChecksum;
    return SendFrame(f, n);
}

bsp::ErrorCode Motor::SendEnable(bool on)
{
    uint8_t f[6] = {config_.node_id, 0xF3, 0xAB,
    (uint8_t)(on ? 0x01 : 0x00), 0x00, kChecksum};
    return SendFrame(f, 6);
}

bsp::ErrorCode Motor::SendFrame(const uint8_t* logical, uint8_t len)
{
    if (logical == nullptr || len == 0)
    {
        return bsp::ErrorCode::ERROR_Init_Failed;
    }

    return uart_.SendRaw(logical, len);
}

bsp::ErrorCode Motor::Ping(MotorInfo& out)
{
    rx_flag_ = false;
    acc_len_ = 0;                        /* 清掉组帧残留 */
    dbg_rx_  = 0;

    /* 用 3A（读状态）做握手：兼容性最好，任何固件都会回复。
       （1F 读版本在部分固件/设置下不回，不适合当心跳） */
    uint8_t f[3] = {config_.node_id, 0x3A, kChecksum};
    if(Motor::SendFrame(f, 3) != bsp::ErrorCode::OK)
    {
        return bsp::ErrorCode::ERROR_HAL_ERROR;
    }
    if(!WaitFrame(200))
    {
        return bsp::ErrorCode::ERROR_TimeOut;
    }

    out.address = config_.node_id;
    out.firmware_version = 0;
    out.is_x_firmware = false;

    return bsp::ErrorCode::OK;
}

void Motor::EnterFault(fault_reason reason)
{
    
    SendVel(0);         
   
    Enable(false);
    fault_reason_  = reason;
    status_ = MotorStatus::fault;
}
    


}
