#pragma once
#include "stm32f1xx_hal.h"   // 直接包 HAL 总头，它内部会再包 hal_conf.h
#include "stdint.h"
#include "error.hpp"

namespace bsp
{
    enum class I2Cmode
    {
        BLOCK,
        IT,
        DMA,
    };

    class I2C

    {
    private:
       I2C_HandleTypeDef*hi2c_;
       uint16_t dev_addr_;
       I2Cmode work_mode_;
    public:
        explicit I2C(I2C_HandleTypeDef*hi2c, uint16_t dev_addr_7bit);

        void Setmode(I2Cmode mode);
        bsp::ErrorCode Transmit(const uint8_t*data, uint16_t size);
        bsp::ErrorCode Receive(uint8_t*data, uint16_t size);
        //寄存器
        bsp::ErrorCode Mem_Write(uint16_t mem_addr, const uint8_t*data, uint16_t mem_size);
        bsp::ErrorCode Mem_Read(uint16_t mem_addr, uint8_t*data, uint16_t mem_size);
    };
    
   
    
}