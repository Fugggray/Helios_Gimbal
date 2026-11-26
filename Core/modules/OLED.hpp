#pragma once
#include "I2C.hpp"

namespace module
{
    class  Oled
    {
        public:
            explicit Oled(bsp::I2C& bus, uint8_t addr = 0x3c);
            bsp::ErrorCode Init();
            void OLED_Update();
            void OLED_Clear();
            void OLED_ClearArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height);
            void OLED_ShowChar(int16_t X, int16_t Y, char Char);
            void OLED_ShowSignedNum(int16_t X, int16_t Y, int32_t Number, uint8_t Length, uint8_t FontSize);
            void OLED_ShowString(int16_t X, int16_t Y, const char *String, uint8_t FontSize);
            void OLED_ShowFloatNum(int16_t X, int16_t Y, float Number, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize);
            void OLED_ShowImage(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, const uint8_t *Image);
            void OLED_ShowNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);


        private:
            bsp::ErrorCode Write_Cmd(uint8_t cmd);
            bsp::ErrorCode Write_Data(const uint8_t* data, uint16_t len);
            uint32_t OLED_Pow(uint32_t X, uint32_t Y);

            bsp::I2C& bus_;

            uint8_t buffer_[1024];               
    };
}