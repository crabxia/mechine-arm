#include "key.h"

uint8_t button_read(void)
{
	// 检测 PA0 引脚是否为低电平，表示按键按下
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0) // 如果按键按下，返回 1
	{
		while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == 0); // 等待松开，防止按键抖动
		return 1;  // 按键按下
	}
	return 0;  // 按键未按下
}
