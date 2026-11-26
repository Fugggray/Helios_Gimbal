#pragma once
#include <stdint.h>

#define OLED_CHN_CHAR_WIDTH

namespace module
{
    struct ChineseCell_t
    {
     char Index[OLED_CHN_CHAR_WIDTH 3];
	uint8_t data[32];	
    };
    extern const uint8_t OLED_F8x16[][16];
    

/*以下为图像声明*/
   
    
       
}