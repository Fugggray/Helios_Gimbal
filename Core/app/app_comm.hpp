#pragma once

#include <stdint.h>
#include "USART.hpp"
#include "app_control.hpp"
#include "algro.hpp"

namespace app
{
    
    class AppComm
    {
       public:
        AppComm(bsp::USART& uart, AppControl& ctrl, module::Algro& algro);

        void Step();            
        void Boot();            

       private:
        void HandleLine();      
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
