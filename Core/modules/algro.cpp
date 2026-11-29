#include "algro.hpp"
#include <math.h>
#define M_PI 3.14159265358979323846
namespace
{
float wrapAngle(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}
}
namespace module
{
   
    Algro::Algro() :  attitude_{0.0f, 0.0f, 0.0f}, last_time_ms_(0){}
    void Algro::Update(const PhyData& imu_data)
    {
        last_gyro_[0] = imu_data.gyro_dps[0];   // X 轴 → roll 角速度
        last_gyro_[1] = imu_data.gyro_dps[1];   // Y 轴 → pitch 角速度
        last_gyro_[2] = imu_data.gyro_dps[2];   // Z 轴 → yaw 角速度
        
        if(last_time_ms_ == 0)
        {
            last_time_ms_ = imu_data.timestamp_ms;
            return;
        }
        float dt = (imu_data.timestamp_ms - last_time_ms_) / 1000.0f;
        last_time_ms_ = imu_data.timestamp_ms;
        if (dt <= 0.0f || dt > 1.0f) 
        {
            return;
        }

        float norm =
            sqrt(imu_data.acc_g[0] * imu_data.acc_g[0] +
                 imu_data.acc_g[1] * imu_data.acc_g[1] +
                 imu_data.acc_g[2] * imu_data.acc_g[2]);
        bool acc_trusted = (fabs(norm - 1.0f) < 0.15f);

        float pitch_pred = attitude_.pitch + imu_data.gyro_dps[1] * dt;
        if(acc_trusted)
        {
            float pitch_acc = atan2(-imu_data.acc_g[0], sqrt(imu_data.acc_g[1] * imu_data.acc_g[1] + imu_data.acc_g[2] * imu_data.acc_g[2])) * 180.0f / M_PI;
            attitude_.pitch = alpha_ * pitch_pred + (1.0f - alpha_) * pitch_acc;
        }
        else
        {
            attitude_.pitch = pitch_pred;
        }
       
        float roll_pred = attitude_.roll + imu_data.gyro_dps[0] * dt;
        if(acc_trusted)
        {
            float roll_acc = atan2(imu_data.acc_g[1], imu_data.acc_g[2]) * 180.0f / M_PI;
            attitude_.roll = alpha_ * roll_pred + (1.0f - alpha_) * roll_acc;
        }
        else
        {
            attitude_.roll = roll_pred;
        }

        attitude_.yaw += imu_data.gyro_dps[2] * dt;


        attitude_.pitch = wrapAngle(attitude_.pitch);
        attitude_.roll = wrapAngle(attitude_.roll);
        attitude_.yaw = wrapAngle(attitude_.yaw);
    }
}