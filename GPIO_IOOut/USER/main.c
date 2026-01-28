#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "delay.h"
#include "mh210x.h"
#include "radar.h"
#include "RS485.h"

//extern uint8_t USART2_Rx_Buf[USART2_RX_BUF_SIZE];  
//extern uint16_t USART2_Rx_Len;                 
//extern uint8_t USART2_Rx_Flag; 



int SER_PutChar (int ch)
{
	while(!USART_GetFlagStatus(USART2,USART_FLAG_TC));
	USART_SendData(USART2, (uint8_t) ch);

	return ch;
}

int fputc(int c, FILE *f)
{
	/* Place your implementation of fputc here */
	/* e.g. write a character to the USART */
	if (c == '\n')
	{
		SER_PutChar('\r');
	}
	return (SER_PutChar(c));
}

int main(void)
{	
	RCC_ClocksTypeDef clocks;
	RCC_GetClocksFreq(&clocks);
	
	Delay_Init();
	RS485_Configuration(9600);
	Radar_Configuration(115200);
	//printf("hello world\n");
	//USART_SendData(USART1,'!'); 
    Delay_Ms(500);    
    uint8_t device[] = {DEVICE_ID};
    rs485_send_resp(RS485_CMD_SET_SLAVE_ID | 0x80, device, 1);
	while(1)
	{
//        if (USART2_Rx_Flag_Active == 1)  
//        {
//            Radar_heartbeat();
//            USART2_Rx_Flag_Active = 0;
//        }
        
        // 处理雷达回复帧
        if (USART2_Rx_Flag_Response == 1)  // 检测到雷达回复帧
        {
            // 校验回复帧有效性
            if (Radar_CheckValidResponse() == 1)
            {
                radar_resp_to_485_resp(USART2_Rx_Buf_Response, USART2_Rx_Len_Response);
            }
            
            // 重置雷达接收状态，准备下一次接收
            Radar_ResetRxState();
            g_radar_state = RADAR_IDLE;
            g_has_valid_response = 0;
       
            memset(rs485_rx_buf, 0, MAX_RS485_BUF_SIZE);
            rs485_rx_len = 0;
            rs485_rx_flag = 0;
        }


		// 处理485串口助手接收的命令
        if (rs485_rx_flag == 1) 
        {
//            uint16_t total_len = rs485_rx_buf[1] + 5;

            // 校验：协议头+sum都正确才回显
            if (rs485_rx_buf[0] == RS485_HEAD)
            {
//                RS485_SendArray(rs485_rx_buf, total_len); 
                rs485_parse_cmd();               
            }

            memset(rs485_rx_buf, 0, MAX_RS485_BUF_SIZE);
            rs485_rx_len = 0;
            rs485_rx_flag = 0;
            
        }
        
        heartbeat_send();
        if(heartbeat == 1)
        {
            Radar_heartbeat();
        }
        
        Delay_Ms(1); 
        
	}
}
