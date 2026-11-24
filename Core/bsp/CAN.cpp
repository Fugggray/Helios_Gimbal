#include "CAN.hpp"

namespace bsp
{
    namespace
    {
        constexpr uint32_t kMaxStdId = 0x7FFU;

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

    // HAL 的回调是 C 全局函数，没有 this，只能靠 hcan 反查出对象
    CAN* CAN::s_instance[CAN::kMaxInstance] = {};

    CAN::CAN(CAN_HandleTypeDef* hcan)
        : hcan_(hcan)
    {
        if (hcan_ == nullptr)
        {
            while(1);
        }
        if(hcan_->Instance != CAN1 )
        {
            hcan_ = nullptr;
            return;
        }
        Attach();
    }

    CAN::~CAN()
    {
        Detach();
    }

    bool CAN::Attach()
    {
        if (hcan_ == nullptr)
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

    void CAN::Detach()
    {
        for (uint8_t i = 0; i < kMaxInstance; ++i)
        {
            if (s_instance[i] == this)
            {
                s_instance[i] = nullptr;
            }
        }
    }

    CAN* CAN::Lookup(CAN_HandleTypeDef* hcan)
    {
        for (uint8_t i = 0; i < kMaxInstance; ++i)
        {
            if (s_instance[i] != nullptr && s_instance[i]->hcan_ == hcan)
            {
                return s_instance[i];
            }
        }
        return nullptr;
    }

    ErrorCode CAN::ConfigFilter(uint32_t id, uint32_t mask, uint32_t fifo, uint8_t bank)
    {
        if (hcan_ == nullptr || id > kMaxStdId || mask > kMaxStdId || bank > 13)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

        // 用 32 位尺度：一组只装一个过滤器，不会留下"另一半掩码为 0 导致全通过"的后门。
        // 标准帧的 11 位 ID 要放进扩展 ID 字段的高位，所以左移 21 位。
        const uint32_t id_field   = (id << 21);
        const uint32_t mask_field = (mask << 21);

        CAN_FilterTypeDef filter = {};
        filter.FilterBank           = bank;
        filter.FilterMode           = CAN_FILTERMODE_IDMASK;
        filter.FilterScale          = CAN_FILTERSCALE_32BIT;
        filter.FilterIdHigh         = (uint16_t)(id_field >> 16);
        filter.FilterIdLow          = (uint16_t)(id_field & 0xFFFFU);
        filter.FilterMaskIdHigh     = (uint16_t)(mask_field >> 16);
        filter.FilterMaskIdLow      = (uint16_t)(mask_field & 0xFFFFU);
        filter.FilterFIFOAssignment = fifo;
        filter.FilterActivation     = ENABLE;

        return ToErrorCode(HAL_CAN_ConfigFilter(hcan_, &filter));
    }

    ErrorCode CAN::Start()
    {
        if (hcan_ == nullptr)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

       
        HAL_StatusTypeDef status = HAL_CAN_Start(hcan_);
        if (status != HAL_OK)
        {
            return ToErrorCode(status);
        }
        
        ErrorCode filter_ret = ConfigFilter(0, 0, CAN_RX_FIFO0, 0);
        if (filter_ret != ErrorCode::OK)
        {
            return filter_ret;
        }

        
        status = HAL_CAN_ActivateNotification(hcan_, CAN_IT_RX_FIFO0_MSG_PENDING);
        if (status != HAL_OK)
        {
            return ToErrorCode(status);
        }

        return ErrorCode::OK;
    }

    ErrorCode CAN::Transmit(const CANMSG& msg)
    {
        if (hcan_ == nullptr || msg.size == 0 || msg.size > 8 || msg.id > kMaxStdId)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

        
        if (HAL_CAN_GetTxMailboxesFreeLevel(hcan_) == 0)
        {
            return ErrorCode::ERROR_Busy;
        }

        CAN_TxHeaderTypeDef tx_header = {};
        tx_header.StdId = msg.id;
        tx_header.ExtId = 0;
        tx_header.IDE   = CAN_ID_STD;
        tx_header.RTR   = CAN_RTR_DATA;
        tx_header.DLC   = msg.size;
        if(msg.is_ext)
        {tx_header.ExtId = msg.id;
        tx_header.IDE = CAN_ID_EXT;}
        else
        {tx_header.ExtId = msg.id;
        tx_header.IDE = CAN_ID_STD;}
        uint32_t mailbox = 0;
        
        HAL_StatusTypeDef status =
            HAL_CAN_AddTxMessage(hcan_, &tx_header, const_cast<uint8_t*>(msg.data), &mailbox);

        return ToErrorCode(status);
    }

    ErrorCode CAN::Receive(CANMSG& msg, uint32_t fifo)
    {
        if (hcan_ == nullptr)
        {
            return ErrorCode::ERROR_Init_Failed;
        }

        CAN_RxHeaderTypeDef rx_header = {};
        HAL_StatusTypeDef status = HAL_CAN_GetRxMessage(hcan_, fifo, &rx_header, msg.data);
        if (status != HAL_OK)
        {
            return ToErrorCode(status);
        }

        msg.id = (rx_header.IDE == CAN_ID_EXT) ? rx_header.ExtId : rx_header.StdId;
        msg.size = (uint8_t)rx_header.DLC;

        return ErrorCode::OK;
    }

    void CAN::SetRxCallback(CAN_RxCallback callback)
    {
        rx_callback_ = callback;
    }

    void CAN::OnRxEvent(CAN_HandleTypeDef* hcan, uint32_t fifo)
    {
        CAN* self = Lookup(hcan);
        if (self == nullptr)
        {
            return;
        }

        
        while (HAL_CAN_GetRxFifoFillLevel(hcan, fifo) > 0)
        {
            CANMSG msg = {};
            if (self->Receive(msg, fifo) != ErrorCode::OK)
            {
                break;
            }
            if (self->rx_callback_ != nullptr)
            {
                self->rx_callback_(msg);
            }
        }
    }
}


extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CAN::OnRxEvent(hcan, CAN_RX_FIFO0);
}

extern "C" void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    bsp::CAN::OnRxEvent(hcan, CAN_RX_FIFO1);
}
