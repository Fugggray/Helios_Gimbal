#pragma once
#include "USART.hpp"

namespace module
{
    struct MotorFeedback
    {
        int32_t pos_raw;
        uint8_t status;
        uint8_t homing_status;
        uint32_t stamp_ms;
        float pos_deg;
        float vel_rpm;
        float current_a;
    };

    struct MotorConfig
    {
        uint8_t node_id;
        uint16_t pulses_per_rev;
        uint16_t max_rpm;
        uint8_t accel;
        uint32_t timeout_ms;
    };

    struct MotorInfo
    {
        uint8_t  firmware_version;
        bool     is_x_firmware;
        uint8_t  address;
    };

    enum class MotorStatus : uint8_t
    {
        ready,
        fault,
        homing,
        offline,
        idle,
    };

    enum class fault_reason : uint8_t
    {
        none,
        timeout,
        error,
    };

    class Motor
    {
    public:
        Motor(bsp::USART& uart, const MotorConfig& config);
        ~Motor();

        bsp::ErrorCode Ping(MotorInfo& out);
        bsp::ErrorCode Init();
        bsp::ErrorCode Home();
        bsp::ErrorCode Setzero();
        bsp::ErrorCode Enable(bool on);

        bsp::ErrorCode SetVel(float rpm);
        bsp::ErrorCode SetPos(float deg, uint16_t move_rpm, uint16_t accel);
        bsp::ErrorCode Stop();

        void Poll(uint32_t now_ms);

        /* 轮询收字节并按 0x6B 帧尾切帧分发。
           控制任务里每周期调一次；WaitFrame 里紧凑循环调它。 */
        void Pump();

        /* 诊断：Pump 累计收到的字节数（Ping 开始时清零） */
        uint16_t RxByteCount() const { return dbg_rx_; }

        /* 诊断：最近一次"切出来的一帧"的前 4 字节，用来分辨
           收到的是自己的回声、还是电机的真应答、还是被截断的应答 */
        uint8_t DbFrameByte(uint8_t i) const
        {
            return (i < 4u) ? dbg_frame_[i] : 0u;
        }
        uint8_t DbFrameLen() const { return dbg_frame_len_; }

        const MotorFeedback& GetFeedback()  const { return feedback_; }
        MotorStatus          GetStatus()    const { return status_; }
        fault_reason         fault()        const { return fault_reason_;}
        bool                 Isready()      const {return status_ == MotorStatus::ready;}

        static void OnUartFrame(const uint8_t* data, uint16_t len);

        bsp::ErrorCode ClearFault();

    private:
        enum class ParamId : uint8_t
        {Microstep, ClosedLoopCurrent, OpenLoopCurrent,
        MotorDirection, MotorType, PostionWindow, Heartbeat};

        bsp::ErrorCode SendEnable(bool on);
        bsp::ErrorCode SendPos(int32_t pos_raw, uint16_t limited_rpm);
        bsp::ErrorCode SendVel(int16_t target_rpm);
        bsp::ErrorCode SendHoming();
        bsp::ErrorCode SendStop();
        bool WaitFrame(uint32_t timeout_ms);

        bsp::ErrorCode SendParam(ParamId id, uint32_t value, bool store);
        bsp::ErrorCode ReadHomingStatus(uint8_t& out);
        bsp::ErrorCode SendFrame(const uint8_t* logical, uint8_t len);

        static Motor* Lookup(uint8_t node_id);
        void EnterFault(fault_reason reason);
        void UpdateFeedback(const uint8_t* data, uint8_t len, uint32_t now);

        bsp::USART&  uart_;
        MotorConfig  config_;
        MotorFeedback feedback_{};
        MotorStatus  status_ = MotorStatus::offline;
        uint8_t      last_code_ = 0;   /* 最近一帧的功能码，用于判别"某条命令有没有被应答" */
        uint32_t last_feedback_ms_ = 0;
        bool zeroed_ = false;
        bool enabled_ = false;
        volatile bool rx_flag_ = false;
        fault_reason fault_reason_ = fault_reason::none;

        uint8_t  acc_[16]  = {0};     /* Pump 的组帧缓冲 */
        uint8_t  acc_len_  = 0;
        uint16_t dbg_rx_   = 0;       /* 诊断用：收到的字节计数 */

        /* 最近一次发送的内容：用来过滤"自己的回声"
           （TX 若串到 RX 上，会把发出去的字节当成电机的应答） */
        uint8_t  tx_buf_[16] = {0};
        uint8_t  tx_len_     = 0;

        /* 诊断：最近切出来的一帧 */
        uint8_t  dbg_frame_[4] = {0};
        uint8_t  dbg_frame_len_ = 0;
    };

}
