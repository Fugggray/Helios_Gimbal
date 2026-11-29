#pragma once
#include "stm32f1xx_hal.h"   // 直接包 HAL 总头，它内部会再包 hal_conf.h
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

    // 串口的板级封装。
    // 和 I2C 最本质的三个区别，直接决定了这个类比 I2C 多出"接收缓冲 + StartRecive"这些东西：
    //   1. 没有地址：串口是点对点，不需要 dev_addr
    //   2. 没有应答：发出去不知道对方收没收到，只能靠上层协议的 CRC/回包来确认
    //   3. 数据随时可能到：异步、无时钟线，必须常驻接收 + 用空闲线(IDLE)切帧
    class USART
    {
    private:
        static constexpr uint8_t kMaxInstance = 4;
        static USART* s_instance[kMaxInstance];

    public:
        explicit USART(UART_HandleTypeDef* huart, uint8_t* rx_buff, uint16_t rx_buff_size);
        ~USART();

        void Setmode(USARTmode mode);

        
        ErrorCode Transmit(const uint8_t* data, uint16_t size);
        ErrorCode Receive(uint8_t* data, uint16_t size);
        ErrorCode StartRecive();

        void     ResetRx() { rx_len_ = 0; }
        uint8_t* GetRxBuffer() { return rx_buff_; }
        uint16_t GetRxLen() const { return rx_len_; }

        // 直接轮询寄存器收字节，完全不依赖中断。
        // 适合"发一帧、立刻紧凑轮询收回应"的问答式通信：
        // 中断 + IDLE 切帧需要总线安静下来才回调，短帧容易错过。
        // 返回本次实际读到的字节数（0 表示当前没有数据）。
        uint16_t PollRaw(uint8_t* out, uint16_t max);

        // 直接写寄存器发字节，不经过 HAL。
        // 和 PollRaw 配对使用，保证收发走同一条已验证可行的路径。
        // 内部每字节都有等待上限，不会死等。
        ErrorCode SendRaw(const uint8_t* data, uint16_t size);

        static void OnRxEvent(UART_HandleTypeDef* huart, uint16_t size);
        static void OnTxDone(UART_HandleTypeDef* huart);
        static void OnError(UART_HandleTypeDef* huart);

    private:
        static USART* Lookup(UART_HandleTypeDef* huart);
        static void   Rearm(USART* self);  

        bool Attach();
        void Detach();

        UART_HandleTypeDef* huart_;
        USARTmode           work_mode_;
        uint8_t*            rx_buff_;       
        uint16_t            rx_buff_size_;  
        uint8_t*            rx_target_;     
        uint16_t            rx_need_;       
        volatile uint16_t   rx_len_;        
    };
}
