/*
 * @Author: beishangyebao 2210476019@qq.com
 * @Date: 2025-12-11 10:20:59
 * @LastEditors: beishangyebao 2210476019@qq.com
 * @LastEditTime: 2026-01-21 14:53:44
 * @FilePath: \projectc:\Users\22104\Desktop\课题相关\can\从站\canopen-slave\bsp\bsp_key.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "bsp_key.h"   



void bsp_key_init()
{		
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_APB2PeriphClockCmd(KEY1_GPIO_CLK, ENABLE);
	RCC_APB2PeriphClockCmd(KEY2_GPIO_CLK, ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;    
	GPIO_InitStructure.GPIO_Pin = KEY1_GPIO_PIN;
	GPIO_Init(KEY1_GPIO_PORT, &GPIO_InitStructure);	
	GPIO_InitStructure.GPIO_Pin = KEY2_GPIO_PIN;
	GPIO_Init(KEY2_GPIO_PORT, &GPIO_InitStructure);
}

uint8_t bsp_key_scan()
{
    uint8_t key_value = 0;

    if(KEY1_GET_STATUS() == 0)
    {
        key_value |= 1<<0;
    }
    if (KEY2_GET_STATUS() == 0)
    {
        key_value |= 1<<1;
    }
    return key_value;
}

/*********************************************END OF FILE**********************/
