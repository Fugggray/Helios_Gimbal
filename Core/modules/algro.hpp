#pragma once
#include "MPU6050.hpp"

namespace module
{
    struct Attitude
    {
        float roll;
        float pitch;
        float yaw;
    };

    class Algro
    {
    public:
        Algro();
        void Update(const PhyData& imu_data);
        Attitude GetAttitude() const { return attitude_; }
        float GyroRate(uint8_t axis) const {return last_gyro_[axis];}
    private:
        Attitude attitude_;
        float alpha_ = 0.98f; 
        uint32_t last_time_ms_; 
        float last_gyro_[3] = {0, 0, 0};
    };
    
}