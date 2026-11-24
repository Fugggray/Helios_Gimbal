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
        uint8_t  data[8];
        uint8_t  size;
        bool is_ext;
    };

    class CAN
    {
    public:
        typedef void (*CAN_RxCallback)(const CANMSG& msg);

        explicit CAN(CAN_HandleTypeDef* hcan);
        ~CAN();

       
        ErrorCode ConfigFilter(uint32_t id, uint32_t mask,
        uint32_t fifo = CAN_RX_FIFO0, uint8_t bank = 0);
        // 启动外设 + 打开接收中断。只能调用一次。
        ErrorCode Start();

        ErrorCode Transmit(const CANMSG& msg);
        ErrorCode Receive(CANMSG& msg, uint32_t fifo);

        void SetRxCallback(CAN_RxCallback callback);      
        static void OnRxEvent(CAN_HandleTypeDef* hcan, uint32_t fifo);

    private:
        static constexpr uint8_t kMaxInstance = 2;
        static CAN* s_instance[kMaxInstance];

        static CAN* Lookup(CAN_HandleTypeDef* hcan);

        bool Attach();
        void Detach();

        CAN_HandleTypeDef* hcan_;
        CAN_RxCallback     rx_callback_ = nullptr;
    };
}
