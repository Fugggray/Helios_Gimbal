#include "I2C.hpp"

namespace bsp
{
    I2C::I2C(I2C_HandleTypeDef*hi2c, uint16_t dev_addr_7bit)
        : hi2c_(hi2c), dev_addr_(dev_addr_7bit << 1), work_mode_(I2Cmode::BLOCK)
    {
    }

    void I2C::Setmode(I2Cmode mode)
    {
        work_mode_ = mode;
    }
    ErrorCode I2C::Transmit(const uint8_t*data, uint16_t size)
    {
        if(hi2c_ == nullptr || data == nullptr || size == 0)
        {
            return ErrorCode::ERROR_Init_Failed;
        }
        HAL_StatusTypeDef status = HAL_ERROR;
        switch(work_mode_)
        {
            case I2Cmode::BLOCK:
                status = HAL_I2C_Master_Transmit(hi2c_, dev_addr_, const_cast<uint8_t*>(data), size, 100);
                break;
            case I2Cmode::IT:
                status = HAL_I2C_Master_Transmit_IT(hi2c_, dev_addr_, const_cast<uint8_t*>(data), size);
                break;
            case I2Cmode::DMA:
                status = HAL_I2C_Master_Transmit_DMA(hi2c_, dev_addr_, const_cast<uint8_t*>(data), size);
                break;
        }
        if(status == HAL_OK)
        {
            return ErrorCode::OK;
        }
        else if(status == HAL_BUSY)
        {
            return ErrorCode::ERROR_Busy;
        }
        else if(status == HAL_TIMEOUT)
        {
            return ErrorCode::ERROR_TimeOut;
        }
        else
        {
            return ErrorCode::ERROR_HAL_ERROR;
        }
    }
    ErrorCode I2C::Receive(uint8_t*data, uint16_t size)
    {
            if(hi2c_ == nullptr || data == nullptr || size == 0)
            {
                return ErrorCode::ERROR_Init_Failed;
            }
            HAL_StatusTypeDef status = HAL_ERROR;
            switch(work_mode_)
            {
                case I2Cmode::BLOCK:
                    status = HAL_I2C_Master_Receive(hi2c_, dev_addr_, data, size, 100);
                    break;
                case I2Cmode::IT:
                    status = HAL_I2C_Master_Receive_IT(hi2c_, dev_addr_, data, size);
                    break;
                case I2Cmode::DMA:
                    status = HAL_I2C_Master_Receive_DMA(hi2c_, dev_addr_, data, size);
                    break;
            }
            if(status == HAL_OK)
            {
                return ErrorCode::OK;
            }
            else if(status == HAL_BUSY)
            {
                return ErrorCode::ERROR_Busy;
            }
            else if(status == HAL_TIMEOUT)
            {
                return ErrorCode::ERROR_TimeOut;
            }
            else
            {
                return ErrorCode::ERROR_HAL_ERROR;
            }
    }
    ErrorCode I2C::Mem_Write(uint16_t mem_addr, const uint8_t*data, uint16_t mem_size)
    {
        if(hi2c_ == nullptr || data == nullptr || mem_size == 0)
        {
            return ErrorCode::ERROR_Init_Failed;
        }
        HAL_StatusTypeDef status = HAL_I2C_Mem_Write(hi2c_, dev_addr_, mem_addr, I2C_MEMADD_SIZE_8BIT, const_cast<uint8_t*>(data), mem_size, 100);
        if(status == HAL_OK)
        {
            return ErrorCode::OK;
        }
        else if(status == HAL_BUSY)
        {
            return ErrorCode::ERROR_Busy;
        }
        else if(status == HAL_TIMEOUT)
        {
            return ErrorCode::ERROR_TimeOut;
        }
        else
        {
            return ErrorCode::ERROR_HAL_ERROR;
        }
    }
    ErrorCode I2C::Mem_Read(uint16_t mem_addr, uint8_t*data, uint16_t mem_size)
    {
        if(hi2c_ == nullptr || data == nullptr || mem_size == 0)
        {
            return ErrorCode::ERROR_Init_Failed;
        }
        HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c_, dev_addr_, mem_addr, I2C_MEMADD_SIZE_8BIT, data, mem_size, 100);
        if(status == HAL_OK)
        {
            return ErrorCode::OK;
        }
        else if(status == HAL_BUSY)
        {
            return ErrorCode::ERROR_Busy;
        }
        else if(status == HAL_TIMEOUT)
        {
            return ErrorCode::ERROR_TimeOut;
        }
        else
        {
            return ErrorCode::ERROR_HAL_ERROR;
        }
    }
}
