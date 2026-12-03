#include "app_diag.hpp"

#include "main.h"          /* HAL_*、GPIOA、USART_TypeDef */
#include "OLED.hpp"        /* module::Oled —— 只有实现文件才需要完整定义 */

extern "C"
{
extern UART_HandleTypeDef huart1;      /* pitch 电机：PA9 = TX, PA10 = RX */
}

#if (DIAG_LEVEL >= 2)

namespace
{

constexpr uint8_t kDiagFont = 16;
}

/* 引脚电平探测：分辨"被驱动"和"悬空" */
void DiagLine(module::Oled& oled, uint32_t hold_ms)
{
    GPIO_InitTypeDef gi{};      /* C++ 值初始化，等价于全 0，且不会触发缺字段警告 */
    gi.Pin   = GPIO_PIN_10;
    gi.Mode  = GPIO_MODE_INPUT;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;

    /* ---- 第一次：内部下拉。 ---- */
    gi.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &gi);
    HAL_Delay(3);

    const uint8_t d = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET) ? 1u : 0u;

    /* ---- 第二次：内部上拉。 ---- */
    gi.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gi);
    HAL_Delay(3);

    const uint8_t u = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET) ? 1u : 0u;

    /* 把 PA10 恢复成 USART1_RX 
       PA10 刚被改成 GPIO 输入，不恢复的话后面的串口接收全部失效。*/
    HAL_UART_DeInit(&huart1);
    HAL_UART_Init(&huart1);

    /* ---- 显示 ---- */
    oled.OLED_Clear();
    oled.OLED_ShowString(0,  0, "PA10", kDiagFont);
    oled.OLED_ShowString(48, 0, "D",    kDiagFont);
    oled.OLED_ShowNum   (64, 0, d, 1,   kDiagFont);
    oled.OLED_ShowString(80, 0, "U",    kDiagFont);
    oled.OLED_ShowNum   (96, 0, u, 1,   kDiagFont);

    oled.OLED_ShowString(0, 16,
                         (d == 1u) ? "TX ACTIVE" : "TX NO DRIVE",
                         kDiagFont);

    oled.OLED_Update();
    HAL_Delay(hold_ms);
}

/*  波特率扫描： */
uint32_t DiagScanBaud(module::Oled& oled, uint32_t hold_ms)
{
    static const uint32_t kBauds[9] = {115200, 9600, 19200, 25000, 38400,
                                       57600, 256000, 512000, 921600};

    const uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();      /* USART1 挂 APB2 */
    USART_TypeDef* const u = huart1.Instance;

    uint32_t found = 0;

    u->CR1 |= (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);

    for (uint8_t i = 0; i < 9 && found == 0; ++i)
    {
        u->BRR = (uint16_t)((pclk2 + kBauds[i] / 2u) / kBauds[i]);

        /* 每个波特率试两个地址：先 1，再广播 0 */
        for (uint8_t a = 0; a < 2 && found == 0; ++a)
        {
            const uint8_t addr = (a == 0) ? 0x01u : 0x00u;
            const uint8_t q[3] = {addr, 0x3A, 0x6B};

         
            for (uint8_t t = 0; t < 4; ++t)
            {
                if (u->SR & (USART_SR_RXNE | USART_SR_ORE)) { (void)u->DR; }
                else { break; }
            }

            /* 发送 3 字节查询 */
            for (uint8_t k = 0; k < 3; ++k)
            {
                uint32_t guard = 200000u;
                while (!(u->SR & USART_SR_TXE) && --guard) { }
                u->DR = q[k];
            }

            /* 最多收 4 个字节 */
            uint16_t n = 0;
            uint8_t  tmp[4] = {0, 0, 0, 0};

            for (uint32_t spin = 0; spin < 700000u && n < 4; ++spin)
            {
                const uint32_t sr = u->SR;

                if (sr & (USART_SR_RXNE | USART_SR_ORE))
                {
                    const uint8_t b = (uint8_t)(u->DR & 0xFFu);
                    if (n < 4) { tmp[n++] = b; }
                }
            }

            /* ★ 必须是完整的 4 字节 3A 应答：
                 地址 + 3A + 状态 + 6B
               否则会把自己发出去的回声（3 字节 01 3A 6B）当成成功 */
            if (n == 4u && tmp[1] == 0x3A && tmp[3] == 0x6B)
            {
                found = kBauds[i];
            }
        }
    }

    /*显示结论 */
    oled.OLED_Clear();

    if (found != 0u)
    {
        oled.OLED_ShowString(0, 0, "BAUD", kDiagFont);
        oled.OLED_ShowNum   (48, 0, found, 6, kDiagFont);

        oled.OLED_ShowString(0, 16,
                             (found == 115200u) ? "baud ok" : "change menu#20",
                             kDiagFont);
    }
    else
    {
        oled.OLED_ShowString(0, 0,  "NO FRAME",       kDiagFont);
        oled.OLED_ShowString(0, 16, "check wire/gnd", kDiagFont);
    }

    oled.OLED_Update();
    HAL_Delay(hold_ms);

    return found;
}

#endif /* DIAG_LEVEL >= 2 */
