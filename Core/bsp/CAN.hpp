#pragma once
#include "stm32f1xx_hal.h"  
#include "stm32f1xx_hal_can.h"
#include "stdint.h"
#include "error.hpp"

namespace bsp
{
    struct CANMSG
    {
        uint32_t id;
        uint8_t data[8];
        uint8_t size;
    };
    class CAN
    {
        public:
        explicit CAN(CAN_HandleTypeDef* hcan);
        ErrorCode Start();
        ErrorCode Transmit(const CANMSG& msg);
        ErrorCode Receive(CANMSG& msg, uint32_t fifo);
        typedef void (*CAN_RxCallback)(const CANMSG& msg);
        void SetRxCallback(CAN_RxCallback callback)
        { rx_callback_ = callback; }

        private:
        CAN_HandleTypeDef* hcan_;
        CAN_RxCallback rx_callback_  = nullptr;
        static constexpr uint8_t kMaxInstance = 2;
        static CAN* s_instance[kMaxInstance];
        static CAN* Lookup(CAN_HandleTypeDef* hcan);
        bool Attach(CAN* can);
        void Detach(CAN* can);
    };
}