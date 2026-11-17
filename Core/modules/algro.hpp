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
    private:
        Attitude attitude_;
        float alpha_ = 0.98f; 
        uint32_t last_time_ms_;
    };
    
}