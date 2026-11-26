#pragma once
#include "CAN.hpp"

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
        bool     is_x_firmware;      // true = X 固件（有力矩模式）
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
        Motor(bsp::CAN& bus_, const MotorConfig& config_);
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

        const MotorFeedback& GetFeedback()  const { return feedback_; }
        MotorStatus          GetStatus()    const { return status_; }
        fault_reason         fault()        const { return fault_reason_;}
        bool                 Isready()      const {return status_ == MotorStatus::ready;}

        static void OnCanFrame(uint8_t id, const uint8_t data[8], uint8_t len);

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

        bsp::ErrorCode PackAndSendCan(const uint8_t*logical, uint8_t len);

        static Motor*Lookup(uint8_t node_id);
        void EnterFault(fault_reason reason);
        void UpdateFeedback(const uint8_t* data, uint8_t len, uint32_t now);
        
        bsp::CAN& bus_;
        MotorConfig config_;
        MotorFeedback feedback_{};
        MotorStatus status_ = MotorStatus::offline;
        uint32_t last_feedback_ms_ = 0;
        bool zeroed_ = false;
        bool enabled_ = false;
        volatile bool rx_flag_ = false;
        fault_reason fault_reason_ = fault_reason::none;
    };

}