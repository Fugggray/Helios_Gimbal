#pragma once
#include "I2C.hpp"

namespace bsp
{
    struct PhyData
    {
        float acc_g[3];
        float gyro_dps[3];
        float temp_c;
        uint32_t timestamp_ms;
    };
    
    class MPU6050
    {
        public:
            explicit MPU6050(bsp::I2C& i2c, uint8_t addr_7bit = 0x68);
            bsp::ErrorCode Init();
            bsp::ErrorCode Update();
            bsp::ErrorCode Calibrate(uint16_t n_samples = 1000);
            const PhyData& GetSample() const { return sample_; }    
            bool IsReady() const { return ready_; }
            uint32_t ErrorCount() const { return error_count_; }        

        private:
            bsp::ErrorCode WriteReg(uint8_t reg, uint8_t value);
            bsp::ErrorCode ReadRegs(uint8_t reg, uint8_t* buf, uint16_t len);
            bsp::I2C& bus_;
            uint8_t addr_;
            PhyData sample_{};
            float gyro_bias_[3] = {0,0,0};
            bool ready_ = false;
            uint32_t error_count_ = 0;
    };

}