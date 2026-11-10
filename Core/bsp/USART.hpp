#pragma once
#include "stm32f1xx_hal_conf.h"
#include "stdint.h"
#include "error.hpp"

namespace bsp
{
    enum class USARTmode
    {
        BLOCK,
        IT,
        DMA,
    };

    class USART
    {
    private:
        UART_HandleTypeDef*huart_;
        USARTmode work_mode_;
        uint8_t* rx_buff_;
        uint16_t rx_buff_size_;
    public:
        explicit USART(UART_HandleTypeDef*huart, uint8_t* rx_buff, uint16_t rx_buff_size);
        void Setmode(USARTmode mode);
        ErrorCode Transmit(const uint8_t*data, uint16_t size);
        ErrorCode Receive(uint8_t*data, uint16_t size);

        ErrorCode StartRecive();
        uint8_t* GetRxBuffer();
        { return rx_buff_; }
    };
}