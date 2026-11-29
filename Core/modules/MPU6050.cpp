#include "MPU6050.hpp"
#include <math.h>
namespace module
{
    MPU6050::MPU6050(bsp::I2C& i2c) : bus_(i2c)
    {}
    bsp::ErrorCode MPU6050::WriteReg(uint8_t reg, uint8_t value)
    {
        return bus_.Mem_Write(reg, &value, 1);
    }
    bsp::ErrorCode MPU6050::ReadRegs(uint8_t reg, uint8_t* buf, uint16_t len)
    {
        return bus_.Mem_Read(reg, buf, len);
    }
    bsp::ErrorCode MPU6050::ReadReg8(uint8_t reg, uint8_t& value)
    {
        return bus_.Mem_Read(reg, &value, 1);
    }
    bsp::ErrorCode MPU6050::Init()
    {
        
        uint8_t who_am_i = 0;
        if (ReadRegs(0x75, &who_am_i, 1) != bsp::ErrorCode::OK || who_am_i != 0x68)
        {
            ready_ = false;
            error_count_++;
            return bsp::ErrorCode::ERROR_Init_Failed;
        }

       
        if (WriteReg(0x6B, 0x80) != bsp::ErrorCode::OK)
        {
            ready_ = false;
            error_count_++;
            return bsp::ErrorCode::ERROR_Init_Failed;
        }
        HAL_Delay(100);

       
        if (WriteReg(0x6B, 0x01) != bsp::ErrorCode::OK ||   // 唤醒 + 时钟源选 X 轴陀螺 PLL
            WriteReg(0x19, 0x04) != bsp::ErrorCode::OK ||   // 采样率 1kHz/(1+4) = 200Hz
            WriteReg(0x1A, 0x05) != bsp::ErrorCode::OK ||   // DLPF 10Hz（降噪优先；改回 0x04 = 20Hz 延迟更小）
            WriteReg(0x1B, 0x08) != bsp::ErrorCode::OK ||   // 陀螺量程 ±500°/s（65.5 LSB/(°/s)）
            WriteReg(0x1C, 0x08) != bsp::ErrorCode::OK)     // 加速度量程 ±4g（8192 LSB/g）
        {
            ready_ = false;
            error_count_++;
            return bsp::ErrorCode::ERROR_Init_Failed;
        }

   
        gyro_bias_[0] = 0.0f;
        gyro_bias_[1] = 0.0f;
        gyro_bias_[2] = 0.0f;
        ready_ = true;
        return bsp::ErrorCode::OK;
    }

    bsp::ErrorCode MPU6050::Update()
    {
        if(!ready_)
        {
            error_count_++;
            return bsp::ErrorCode::ERROR_HAL_ERROR;
        }
        uint8_t buf[14] = {};
        if (ReadRegs(0x3B, buf, 14) != bsp::ErrorCode::OK)
        {
            error_count_++;
            return bsp::ErrorCode::ERROR_HAL_ERROR;
        }
        sample_.raw_acc[0] = static_cast<int16_t>((buf[0] << 8) | buf[1]);
        sample_.raw_acc[1] = static_cast<int16_t>((buf[2] << 8) | buf[3]);
        sample_.raw_acc[2] = static_cast<int16_t>((buf[4] << 8) | buf[5]);

        sample_.raw_gyro[0] = static_cast<int16_t>((buf[8] << 8) | buf[9]);
        sample_.raw_gyro[1] = static_cast<int16_t>((buf[10] << 8) | buf[11]);
        sample_.raw_gyro[2] = static_cast<int16_t>((buf[12] << 8) | buf[13]);

        sample_.acc_g[0] = static_cast<float>(sample_.raw_acc[0]) / 8192.0f;
        sample_.acc_g[1] = static_cast<float>(sample_.raw_acc[1]) / 8192.0f;
        sample_.acc_g[2] = static_cast<float>(sample_.raw_acc[2]) / 8192.0f;

        sample_.gyro_dps[0] = static_cast<float>(sample_.raw_gyro[0]) / 65.5f - gyro_bias_[0];
        sample_.gyro_dps[1] = static_cast<float>(sample_.raw_gyro[1]) / 65.5f - gyro_bias_[1];
        sample_.gyro_dps[2] = static_cast<float>(sample_.raw_gyro[2]) / 65.5f - gyro_bias_[2];

        sample_.temp_c = static_cast<float>(static_cast<int16_t>((buf[6] << 8) | buf[7])) / 340.0f + 36.53f;
        sample_.timestamp_ms = HAL_GetTick();
        return bsp::ErrorCode::OK;
    }

    bsp::ErrorCode MPU6050::Calibrate(uint16_t n_samples)
    {
        if (n_samples == 0 || n_samples > 5000)
        {
            return bsp::ErrorCode::ERROR_Calibration_Failed;
        }

        float sum[3] = {0, 0, 0};
        float sq[3]  = {0, 0, 0};

        uint16_t ok_cnt   = 0;
        uint16_t fail_cnt = 0;

        while (ok_cnt < n_samples)
        {
            if (Update() != bsp::ErrorCode::OK)
            {
                if (++fail_cnt > 20)
                {
                    last_var_ = -1.0f;
                    return bsp::ErrorCode::ERROR_Calibration_Failed;
                }
                continue;
            }

            for (int axis = 0; axis < 3; axis++)
            {
                float raw = sample_.gyro_dps[axis] + gyro_bias_[axis];
                sum[axis] += raw;
                sq[axis]  += raw * raw;
            }

            ++ok_cnt;
            HAL_Delay(5);
        }

        float mean[3] = {0, 0, 0};
        float max_var = 0.0f;

        for (int axis = 0; axis < 3; axis++)
        {
            mean[axis] = sum[axis] / (float)n_samples;

            float variance = (sq[axis] / (float)n_samples) - (mean[axis] * mean[axis]);

            if (variance > max_var)
            {
                max_var = variance;
            }
        }

        last_var_ = max_var;

        if (max_var > 10.0f)
        {
            return bsp::ErrorCode::ERROR_Calibration_Failed;
        }

        for (int axis = 0; axis < 3; axis++)
        {
            gyro_bias_[axis] = mean[axis];
        }

        return bsp::ErrorCode::OK;
    }
}
