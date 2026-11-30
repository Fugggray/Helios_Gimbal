#pragma once

#include <stdint.h>
#include "USART.hpp"
#include "app_control.hpp"
#include "algro.hpp"

namespace app
{
    /* ============================================================================
     *  蓝牙命令模块（HC-05 / 任何串口透传模块）
     *
     *  线路：USART3 = PB10(TX) / PB11(RX)，115200
     *  手机串口助手发文本命令，以 \n 或 \r 结尾。
     *
     *  命令表：
     *    Y <deg>            绝对 yaw 目标
     *    P <deg>            绝对 pitch 目标
     *    A                  对齐：把当前姿态设为目标（不产生运动）
     *    H                  回中：目标 (0, 0)
     *    E                  使能（上力矩）
     *    Z                  停车并失能（松轴）
     *    G <rpm>            重力前馈系数，0 = 关闭
     *    D <gain> <alpha>   扰动观测器：补偿强度 / 低通系数
     *    R <dps>            目标角速度前馈（跟随模式）
     *    L <ymin> <ymax> <pmin> <pmax>   软限位（度）
     *    ?                  查询状态
     * ========================================================================== */
    class AppComm
    {
       public:
        AppComm(bsp::USART& uart, AppControl& ctrl, module::Algro& algro);

        void Step();            /* 每 10ms 调一次：收字节、拼行、解析 */
        void Boot();            /* 上电欢迎语 */

       private:
        void HandleLine();      /* 解析 line_ */
        void SendStatus();
        void Reply(const char* s);

        bsp::USART&    uart_;
        AppControl&    ctrl_;
        module::Algro& algro_;

        char    line_[40];
        uint8_t len_   = 0;
        bool    ovf_   = false;
    };
}
