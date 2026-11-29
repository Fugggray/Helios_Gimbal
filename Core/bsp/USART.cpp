#include "USART.hpp"

namespace bsp
{
    namespace
    {
        // 阻塞模式的超时：115200 波特率下 1 个字节约 87us，
        // 100ms 足够发几十个字节，又不至于在控制环里卡死太久。
        constexpr uint32_t kBlockTimeoutMs = 100;

        inline ErrorCode ToErrorCode(HAL_StatusTypeDef status)
        {
            switch (status)
            {
                case HAL_OK:      return ErrorCode::OK;
                case HAL_BUSY:    return ErrorCode::ERROR_Busy;
                case HAL_TIMEOUT: return ErrorCode::ERROR_TimeOut;
                default:          return ErrorCode::ERROR_HAL_ERROR;
            }
        }
    }

    // 实例表：HAL 的回调是 C 全局函数，没有 this 指针，
    // 只能靠 huart 反查出对应的 C++ 对象。I2C 靠 dev_addr 区分设备，
    // 串口没有地址，就靠这个表区分"是哪个串口"。
    USART* USART::s_instance[USART::kMaxInstance] = {};

    USART::USART(UART_HandleTypeDef* huart, uint8_t* rx_buff, uint16_t rx_buff_size)
        : huart_(huart),
          work_mode_(USARTmode::BLOCK),
          rx_buff_(rx_buff),
          rx_buff_size_(rx_buff_size),
          rx_target_(rx_buff),
          rx_need_(rx_buff_size),
          rx_len_(0)
    {
        Attach();
    }

    USART::~USART()
    {
        Detach();
    }

    bool USART::Attach()
    {
        if (huart_ == nullptr)
        {
            return false;
        }
        for (uint8_t i = 0; i < kMaxInstance; ++i)
        {
            if (s_instance[i] == this)
            {
                return true;
            }
            if (s_instance[i] == nullptr)
            {
                s_instance[i] = this;
                return true;
            }
        }
        return false;   // 表满了：回调将找不到这个对象，请把 kMaxInstance 调大
    }

    void USART::Detach()
    {
        for (uint8_t i = 0; i < kMaxInstance; ++i)
        {
            if (s_instance[i] == this)
            {
                s_instance[i] = nullptr;
            }
        }
    }

    USART* USART::Lookup(UART_HandleTypeDef* huart)
    {
        for (uint8_t i = 0; i < kMaxInstance; ++i)
        {
            if (s_instance[i] != nullptr && s_instance[i]->huart_ == huart)
            {
                return s_instance[i];
            }
        }
        return nullptr;
    }

    void USART::Setmode(USARTmode mode)
    {
        work_mode_ = mode;
    }

    ErrorCode USART::Transmit(const uint8_t* data, uint16_t size)
    {
        if (huart_ == nullptr || data == nullptr || size == 0)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

        // HAL 的 UART 接口是历史遗留的非 const 形参，这里没法避免 const_cast
        uint8_t* p = const_cast<uint8_t*>(data);

        // 发送一律用阻塞方式：
        //   IT/DMA 发送是"异步"的，函数返回时数据还没发完，
        //   调用方的栈缓冲（如 SendParam 里的 f[]）一旦返回就失效 → 发出野数据；
        //   而且连续发送会返回 HAL_BUSY。
        //   帧最长十几字节，115200 下阻塞发送只要 ~1ms，值得。
        HAL_StatusTypeDef status = HAL_UART_Transmit(huart_, p, size, kBlockTimeoutMs);
        return ToErrorCode(status);
    }

    ErrorCode USART::Receive(uint8_t* data, uint16_t size)
    {
        if (huart_ == nullptr || data == nullptr || size == 0)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

        rx_len_    = 0;
        rx_target_ = data;
        rx_need_   = size;

        HAL_StatusTypeDef status = HAL_ERROR;
        switch (work_mode_)
        {
            case USARTmode::BLOCK:
                // 和 I2C 的 HAL_I2C_Master_Receive 一样是一次"事务"，
                // 但串口没有 ACK：收满 size 个字节才返回 OK，少一个就 TIMEOUT。
                status = HAL_UART_Receive(huart_, data, size, kBlockTimeoutMs);
                if (status == HAL_OK)
                {
                    rx_len_ = size;
                }
                break;
            case USARTmode::IT:
                status = HAL_UARTEx_ReceiveToIdle_IT(huart_, data, size);
                break;
            case USARTmode::DMA:
                status = HAL_UARTEx_ReceiveToIdle_DMA(huart_, data, size);
                break;
            default:
                return ErrorCode::ERROR_Init_Failed;
        }
        return ToErrorCode(status);
    }

    ErrorCode USART::StartRecive()
    {
        if (huart_ == nullptr || rx_buff_ == nullptr || rx_buff_size_ == 0)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

        rx_len_    = 0;
        rx_target_ = rx_buff_;
        rx_need_   = rx_buff_size_;

        if (work_mode_ == USARTmode::BLOCK)
        {
            HAL_StatusTypeDef status = HAL_UART_Receive(huart_, rx_buff_, rx_buff_size_, kBlockTimeoutMs);
            if (status == HAL_OK)
            {
                rx_len_ = rx_buff_size_;
            }
            return ToErrorCode(status);
        }

        HAL_StatusTypeDef status = (work_mode_ == USARTmode::IT)
                                       ? HAL_UARTEx_ReceiveToIdle_IT(huart_, rx_buff_, rx_buff_size_)
                                       : HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buff_, rx_buff_size_);
        return ToErrorCode(status);
    }

    // 直接轮询寄存器收字节，完全不依赖中断。
    // 问答式通信（发一帧、马上等回帧）用它最稳：
    // 中断 + IDLE 切帧要等总线安静才回调，短帧容易错过；
    // 而 RDR 只有 1 字节深，等 1ms 再读就已经被后续字节顶掉了。
    uint16_t USART::PollRaw(uint8_t* out, uint16_t max)
    {
        if (huart_ == nullptr || huart_->Instance == nullptr || out == nullptr || max == 0)
        {
            return 0;
        }

        USART_TypeDef* const u = huart_->Instance;

        uint16_t n = 0;
        while (n < max)
        {
            const uint32_t sr = u->SR;

            if (!(sr & (USART_SR_RXNE | USART_SR_ORE)))
            {
                break;
            }

            const uint8_t b = (uint8_t)(u->DR & 0xFFu);

            /* 读 DR 会同时清掉 RXNE 和 ORE。
               STM32F1 上发生 ORE 时，DR 里留的是【先前收到的那个字节】，
               它是有效的；被硬件丢掉的是"新到的那个字节"。
               所以这里必须把这个字节收下，不能因为 ORE 就丢弃
               —— 之前那样写，每溢出一次就白丢一个有效字节，
               会把 4 字节的电机应答打成 3 字节。 */
            out[n++] = b;
        }
        return n;
    }

    // 直接写寄存器发字节。和 PollRaw 配对，收发走同一条已验证可行的路径。
    ErrorCode USART::SendRaw(const uint8_t* data, uint16_t size)
    {
        if (huart_ == nullptr || huart_->Instance == nullptr || data == nullptr || size == 0)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

        USART_TypeDef* const u = huart_->Instance;

        for (uint16_t i = 0; i < size; ++i)
        {
            uint32_t guard = 200000u;

            while (!(u->SR & USART_SR_TXE) && --guard) { }

            if (guard == 0u)                 // 等不到发送寄存器空，直接报错
            {
                return ErrorCode::ERROR_HAL_ERROR;
            }

            u->DR = data[i];
        }

        return ErrorCode::OK;
    }

    void USART::Rearm(USART* self)
    {
        if (self == nullptr || self->huart_ == nullptr)
        {
            return;
        }
        // 一次性 Receive() 的缓冲不自动续收，只有常驻缓冲才自动重挂
        if (self->rx_target_ != self->rx_buff_)
        {
            return;
        }        if (self->work_mode_ == USARTmode::IT)
        {
            HAL_UARTEx_ReceiveToIdle_IT(self->huart_, self->rx_buff_, self->rx_need_);
        }
        else if (self->work_mode_ == USARTmode::DMA)
        {
            HAL_UARTEx_ReceiveToIdle_DMA(self->huart_, self->rx_buff_, self->rx_need_);
        }
    }

    // 收到一段数据（空闲线触发，或缓冲被填满触发）。
    // 这就是串口相对 I2C 最不一样的地方：I2C 由 STOP 条件天然告诉你"这一笔结束了"，
    // 串口没有边界，只能靠 IDLE 空闲中断 / 长度 / 帧头帧尾 + 超时来判断一帧结束。
    void USART::OnRxEvent(UART_HandleTypeDef* huart, uint16_t size)
    {
        USART* self = Lookup(huart);
        if (self == nullptr)
        {
            return;
        }
        self->rx_len_ = size;
        Rearm(self);
    }

    void USART::OnTxDone(UART_HandleTypeDef* huart)
    {
        (void)huart;   // 目前不需要做什么，留作通知上层"这包发完了"的挂点
    }

   
    void USART::OnError(UART_HandleTypeDef* huart)
    {
        USART* self = Lookup(huart);
        if (self == nullptr)
        {
            return;
        }
        __HAL_UART_CLEAR_OREFLAG(huart);   
        self->rx_len_ = 0;
        Rearm(self);
    }
}

// ---- 把 HAL 的全局回调接到类上 ----
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    bsp::USART::OnRxEvent(huart, Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    bsp::USART::OnTxDone(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    bsp::USART::OnError(huart);
}
