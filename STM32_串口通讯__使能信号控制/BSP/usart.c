#include "usart.h"

/**********************************************************
***	Emm_V5.0步进闭环控制例程
***	编写作者：ZHANGDATOU
***	技术支持：张大头闭环伺服
***	淘宝店铺：https://zhangdatou.taobao.com
***	CSDN博客：http s://blog.csdn.net/zhangdatou666
***	qq交流群：262438510
**********************************************************/

__IO bool rxFrameFlag = false;
__IO uint8_t rxCmd[FIFO_SIZE] = {0};
__IO uint8_t rxCount = 0;



// 定义接收缓冲区（UART2）
#define RX2_BUFFER_SIZE  128
uint8_t rx2Buffer[RX2_BUFFER_SIZE];
uint16_t rx2Index = 0;

// 存储接收到的四个电机角度
float motorAngles[4] = {0.0f, 0.0f, 0.0f, 0.0f};

/**
	* @brief   USART1中断函数
	* @param   无
	* @retval  无
	*/
void USART1_IRQHandler(void)
{
	__IO uint16_t i = 0;

/**********************************************************
***	串口接收中断
**********************************************************/
	if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
	{
		// 未完成一帧数据接收，数据进入缓冲队列
		fifo_enQueue((uint8_t)USART1->DR);

		// 清除串口接收中断
		USART_ClearITPendingBit(USART1, USART_IT_RXNE);
	}

/**********************************************************
***	串口空闲中断
**********************************************************/
	else if(USART_GetITStatus(USART1, USART_IT_IDLE) != RESET)
	{
		// 先读SR再读DR，清除IDLE中断
		USART1->SR; USART1->DR;

		// 提取一帧数据命令
		rxCount = fifo_queueLength(); for(i=0; i < rxCount; i++) { rxCmd[i] = fifo_deQueue(); }

		// 一帧数据接收完成，置位帧标志位
		rxFrameFlag = true;
	}
}


/**
	* @brief   USART发送多个字节
	* @param   无
	* @retval  无
	*/
void usart_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
	__IO uint8_t i = 0;
	
	for(i=0; i < len; i++) { usart_SendByte(cmd[i]); }
}

/**
	* @brief   USART发送一个字节
	* @param   无
	* @retval  无
	*/
void usart_SendByte(uint16_t data)
{
	__IO uint16_t t0 = 0;
	
	USART1->DR = (data & (uint16_t)0x01FF);

	while(!(USART1->SR & USART_FLAG_TXE))
	{
		++t0; if(t0 > 8000)	{	return; }
	}
}



/**
  * @brief   USART2中断服务程序
  * @param   无
  * @retval  无
  */
 void USART2_IRQHandler(void)
 {
	 // 检查是否是接收到数据的中断
	 if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
	 {
		 // 读取接收到的数据
		 uint8_t receivedData = USART_ReceiveData(USART2);
 
		 // 如果缓冲区未满，将接收到的数据存入缓冲区
		 if (rx2Index < RX2_BUFFER_SIZE)
		 {
			 rx2Buffer[rx2Index++] = receivedData;
		 }
 
		 // 清除接收中断标志
		 USART_ClearITPendingBit(USART2, USART_IT_RXNE);
	 }
 }


/**
  * @brief   从接收缓冲区获取数据（UART2）
  * @param   无
  * @retval  数据
  */
 uint8_t uart2_receive_data(void)
 {
	 if (rx2Index > 0)
	 {
		 uint8_t data = rx2Buffer[0];  // 获取第一个字节
		 for (int i = 0; i < rx2Index - 1; i++)  // 将缓冲区数据往前移
		 {
			 rx2Buffer[i] = rx2Buffer[i + 1];
		 }
		 rx2Index--;  // 更新缓冲区的索引
		 return data;
	 }
	 else
	 {
		 return 0;  // 缓冲区为空
	 }
 }
 