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
   
    
     Motor::Motor(bsp::CAN& bus, const MotorConfig& config) : bus_(bus), config_(config)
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
        MotorInfo info;
        if(Ping(info) !=bsp::ErrorCode::OK)
        {
            return bsp::ErrorCode::ERROR_TimeOut;
        }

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
         if(SendParam(ParamId::Heartbeat, 200, true) != bsp::ErrorCode::OK)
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

     bool Motor::WaitFrame(uint32_t timeout_ms)
     {
        uint32_t st = HAL_GetTick();
        while ((HAL_GetTick() - st) < timeout_ms)
        {
            if(rx_flag_ == true)
            {rx_flag_ = false; return true;}
            HAL_Delay(1);
        }
        return false;
     }

     bsp::ErrorCode Motor::ReadHomingStatus(uint8_t& out)
     {
        uint8_t f [3] = {config_.node_id, 0x3B, kChecksum};
        if(PackAndSendCan(f,3) != bsp::ErrorCode::OK)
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
        if(PackAndSendCan(f, 5) != bsp::ErrorCode::OK)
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
        PackAndSendCan(abort, 4);
        EnterFault(fault_reason::timeout);
        return bsp::ErrorCode::ERROR_TimeOut;        
     }

     bsp::ErrorCode Motor::Setzero()
     {
        uint8_t f[5] = {config_.node_id, 0x93, 0x88, 0x01, kChecksum};
        zeroed_ = true;
        return PackAndSendCan(f, 5);
     }

     bsp::ErrorCode Motor::SetVel(float target_rpm)
     {
        if(status_ != MotorStatus::idle && status_ != MotorStatus::ready)
        {return bsp::ErrorCode::ERROR_Busy;}
        if (target_rpm >  config_.max_rpm) target_rpm =  config_.max_rpm;
        if (target_rpm < -config_.max_rpm) target_rpm = -config_.max_rpm;

        uint8_t dir = (target_rpm >= 0) ? 0x00 : 0x01;
        uint16_t v = (uint16_t)((target_rpm >=0)? target_rpm : -target_rpm);
        uint8_t acc = 10;
        uint8_t f[8] = {config_.node_id, 0xF6, dir, (uint8_t)(v>>8), (uint8_t)(v & 0xFF), acc, 0x00, kChecksum};
        return PackAndSendCan(f, 8);
     }

     bsp::ErrorCode Motor::SendVel(int16_t target_rpm)
    {
    const int32_t max_i = (int32_t)config_.max_rpm;

    int32_t rpm = (int32_t)target_rpm;
    if (rpm >  max_i) rpm =  max_i;
    if (rpm < -max_i) rpm = -max_i;

    const uint8_t  dir = (rpm >= 0) ? 0x00 : 0x01;
    const uint16_t mag = (uint16_t)((rpm >= 0) ? rpm : -rpm);

    uint8_t f[8] = {config_.node_id, 0xF6, dir,
                    (uint8_t)(mag >> 8), (uint8_t)(mag & 0xFF),
                    config_.accel, 0x00, kChecksum};

    return PackAndSendCan(f, 8);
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
            
        return PackAndSendCan(f, 13);      
    }

     bsp::ErrorCode Motor::Stop()
    {   
    uint8_t f[5] = { config_.node_id, 0xFE, 0x98, 0x00, kChecksum };
    return PackAndSendCan(f, 5);
    }

    void Motor::Poll(uint32_t now_ms)
    {
        if((status_ == MotorStatus::ready || status_ == MotorStatus::homing) && (now_ms -last_feedback_ms_) > config_.timeout_ms)
        {
            EnterFault(fault_reason::timeout);
        }
    }

    void Motor::OnCanFrame(uint8_t id, const uint8_t* data, uint8_t len)
    {
        Motor* m = g_registry[id];
        if(m == nullptr) {return;}
        m->UpdateFeedback(data, len, HAL_GetTick());
    }
    void Motor::UpdateFeedback(const uint8_t* d, uint8_t len, uint32_t now)
{
    if (len < 2) return;                   

    const uint8_t code = d[0];             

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
        int32_t raw = (int32_t)((d[2] << 24) | (d[3] << 16) | (d[4] << 8) | d[5]);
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
    return PackAndSendCan(f, n);
}

bsp::ErrorCode Motor::SendEnable(bool on)
{
    uint8_t f[6] = {config_.node_id, 0xF3, 0xAB,
    (uint8_t)(on ? 0x01 : 0x00), 0x00, kChecksum};
    return PackAndSendCan(f, 6);
}

bsp::ErrorCode Motor::PackAndSendCan(const uint8_t* logical, uint8_t len)
{
    const uint8_t addr = logical[0];
    const uint8_t code = logical[1];
    const uint8_t* body = logical + 2;
    const uint8_t  body_len = len - 2;

    uint8_t packet = 0;
    for (uint8_t i = 0; i < body_len; i += 7)
    {
        uint8_t chunk = (body_len - i > 7) ? 7 : (body_len - i);

        bsp::CANMSG msg{};
        msg.id     = ((uint32_t)addr << 8) | packet;   // ★ 扩展帧 ID
        msg.is_ext = true;
        msg.data[0] = code;                            // 每包都带功能码
        for (uint8_t k = 0; k < chunk; ++k) msg.data[1 + k] = body[i + k];
        msg.size = 1 + chunk;

        bsp::ErrorCode r = bus_.Transmit(msg);
        if (r != bsp::ErrorCode::OK) return r;
        ++packet;
    }
    return bsp::ErrorCode::OK;
}

bsp::ErrorCode Motor::Ping(MotorInfo& out)
{
    rx_flag_ = false;
    
    uint8_t f[3] = {config_.node_id, 0x1F, kChecksum};
    if(Motor::PackAndSendCan(f, 3) != bsp::ErrorCode::OK)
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
