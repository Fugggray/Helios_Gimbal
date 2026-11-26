#include "OLED.hpp"
#include <string.h>
#include "OLED_data.hpp"
#include <math.h>

namespace module
{
    Oled::Oled(bsp::I2C& bus, uint8_t addr) : bus_(bus)
    {
        (void)addr;              /* 设备地址由 bsp::I2C 对象持有，这里不再保存 */
        memset(buffer_, 0, sizeof(buffer_));
    }
   bsp::ErrorCode Oled::Write_Cmd(uint8_t cmd)
   {
    return bus_.Mem_Write(0x00, &cmd, 1);
   }
   bsp::ErrorCode Oled::Write_Data(const uint8_t* data, uint16_t len)
   {
    return bus_.Mem_Write(0x40, data, len);
   }
   bsp::ErrorCode Oled::Init()
   {
     static const uint8_t seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1,
        0xDB, 0x30, 0xA4, 0xA6, 0x8D, 0x14, 0xAF
    };

    for (uint8_t c : seq)
        if (Write_Cmd(c) != bsp::ErrorCode::OK)
            return bsp::ErrorCode::ERROR_Init_Failed;


    OLED_Clear();
    OLED_Update();
    return bsp::ErrorCode::OK;
   }

   uint32_t Oled::OLED_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;	
	while (Y --)			
	{
		Result *= X;		
	}
	return Result;
}

   void Oled::OLED_Clear()
   {
    memset(buffer_, 0, sizeof(buffer_));
   }
    void Oled::OLED_ClearArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height)
{
	int16_t i, j;
	
	for (j = Y; j < Y + Height; j ++)		
	{
		for (i = X; i < X + Width; i ++)	
		{
			if (i >= 0 && i <= 127 && j >=0 && j <= 63)				
			{
				buffer_[(j / 8) * 128 + i] &= (uint8_t)~(0x01 << (j % 8));	
			}
		}
	}
}
   void Oled::OLED_Update()
    {
	for(uint8_t page = 0; page < 8; page++ )
    {
       Write_Cmd(0xB0 + page);             
        Write_Cmd(0x00);                     
        Write_Cmd(0x10);                   
        Write_Data(&buffer_[page * 128], 128);   
    
    }
    }
    void Oled::OLED_ShowChar(int16_t X, int16_t Y, char Char)
    {
         if (Char < ' ' || Char > '~') Char = '?'; 
        OLED_ShowImage(X, Y, 8, 16, OLED_F8x16[Char - ' ']);
    }

    void Oled::OLED_ShowString(int16_t X, int16_t Y, const char *String, uint8_t FontSize)
    {
	const uint8_t w = FontSize / 2;          /* 8x16 字库：字符宽度 = 字号/2 */
	uint8_t i;
	for (i = 0; String[i] != '\0'; i++)		
	{
		OLED_ShowChar(X + i * w, Y, String[i]);
	}
    }

    void Oled::OLED_ShowNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
    {
    const uint8_t w = FontSize / 2;          /* 字符宽度 */
    uint8_t i;
	for (i = 0; i < Length; i++)				
	{

		OLED_ShowChar(X + i * w, Y, Number / OLED_Pow(10, Length - i - 1) % 10 + '0');
    }
    }
    
    void Oled::OLED_ShowSignedNum(int16_t X, int16_t Y, int32_t Number, uint8_t Length, uint8_t FontSize)
{
	uint8_t i;
	const uint8_t w = FontSize / 2;          /* 字符宽度 */
	uint32_t Number1;
	
	if (Number >= 0)						
	{
		OLED_ShowChar(X, Y, '+');	
		Number1 = (uint32_t)Number;					
	}
	else									
	{
		OLED_ShowChar(X, Y, '-');	
		Number1 = (uint32_t)(-(int64_t)Number);     /* 防 INT32_MIN 溢出 */
	}
	
	for (i = 0; i < Length; i++)									
	{						
		OLED_ShowChar(X + (i + 1) * w, Y, Number1 / OLED_Pow(10, Length - i - 1) % 10 + '0');
	}
}

    void Oled::OLED_ShowFloatNum(int16_t X, int16_t Y, float Number, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize)
    {
        uint32_t PowNum, IntNum, FraNum;
        const uint8_t w = FontSize / 2;          /* 字符宽度：8x16 字库 → 8 */
	
	if (Number >= 0)						
	{
		OLED_ShowChar(X, Y, '+');	
	}
	else									
	{
		OLED_ShowChar(X, Y, '-');	
		Number = -Number;					
	}
	
	
	IntNum = Number;						
	Number -= IntNum;						
	PowNum = OLED_Pow(10, FraLength);		
	FraNum = (uint32_t)roundf(Number * (float)PowNum);
	IntNum += FraNum / PowNum;
	if (FraNum >= PowNum) { FraNum -= PowNum; }   /* 进位后把超出部分减掉 */
	
	
	OLED_ShowNum(X + w, Y, IntNum, IntLength, FontSize);
	
	
	OLED_ShowChar(X + (IntLength + 1) * w, Y, '.');
	
	
	OLED_ShowNum(X + (IntLength + 2) * w, Y, FraNum, FraLength, FontSize);
    }

    void Oled::OLED_ShowImage(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, const uint8_t* Image)
    {
    if (Width == 0 || Height == 0) return;

   
    OLED_ClearArea(X, Y, Width, Height);

    
    int16_t Page  = Y / 8;
    int16_t Shift = Y % 8;
    if (Y < 0)                       
    {
        Page  -= 1;
        Shift += 8;
    }

    const uint8_t pages  = (uint8_t)((Height - 1) / 8 + 1);   
    const uint8_t last_bits = (uint8_t)(Height % 8);           

    for (uint8_t j = 0; j < pages; j++)
    {
        for (uint8_t i = 0; i < Width; i++)
        {
            const int16_t x = X + i;
            if (x < 0 || x > 127) continue;                  

            uint8_t data = Image[j * Width + i];

          
            if (last_bits != 0 && j == pages - 1)
                data &= (uint8_t)((1u << last_bits) - 1);

            
            const int16_t p1 = Page + j;
            if (p1 >= 0 && p1 <= 7)
                buffer_[p1 * 128 + x] |= (uint8_t)(data << Shift);

           
            const int16_t p2 = Page + j + 1;
            if (p2 >= 0 && p2 <= 7)
                buffer_[p2 * 128 + x] |= (uint8_t)(data >> (8 - Shift));
        }
    }
    }
}
