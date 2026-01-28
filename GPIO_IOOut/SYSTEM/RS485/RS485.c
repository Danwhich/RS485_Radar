#include "RS485.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "delay.h"
#include "mh210x.h"
#include "radar.h"

//485接收变量
uint8_t rs485_rx_buf[MAX_RS485_BUF_SIZE] = {0};
uint16_t rs485_rx_len = 0;
uint8_t rs485_rx_flag = 0;

uint8_t DEVICE_ID = 0x01;


uint32_t heartbeat_timeout = 0;

//uint8_t radar_resp_flag = 0; // 默认无雷达回复

void RS485_Configuration(uint32_t bound)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9; 
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	
	USART_InitStructure.USART_BaudRate = bound;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

	USART_Init(USART1, &USART_InitStructure);
	USART_Cmd(USART1, ENABLE);
    
    // 使能接收中断
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    
    // 配置中断优先级
    NVIC_InitStructure.NVIC_IRQChannel                    = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
    USART_Cmd(USART1, ENABLE);
	
}

// 发送单个字节
void RS485_SendByte(uint8_t data)
{
    //while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET); 
    USART_SendData(USART1, data);
//	  Delay_Us(50); 
    // 等待当前字节传输完成（TC），确保字节发送完整
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
//	
//	  USART_ClearFlag(USART1, USART_FLAG_TC);
	
}

// 发送数组
void RS485_SendArray(uint8_t *arr, uint16_t len)
{
	if (arr == NULL || len == 0) return;
	//发送前关闭USART1接收中断，避免自收干扰
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);
    
    uint16_t i;
    for (i = 0; i < len; i++)
    {
        RS485_SendByte(arr[i]);
    }
		
    while(USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
}

// RS485发送字符串（适配USART2，带换行）
//void RS485_SendString(const char* str)
//{
//    if (str == NULL) return;
//    uint16_t len = strlen(str);
//    for (uint16_t i = 0; i < len; i++)
//    {
//        RS485_SendByte(str[i]);
//    }
////    RS485_SendByte('\r');  // 回车
////    RS485_SendByte('\n');  // 换行
//    Delay_Ms(5);            // 帧间延时，避免刷屏
//}

//// 485发送函数：仅原样发送字节数组（无任何打印）
//void rs485_send_frame(uint8_t *tx_buf, uint16_t tx_len) 
//{   
//    // 逐字节发送（字节级原样发送）
//    for (uint16_t i = 0; i < tx_len; i++) {
//        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
//        USART_SendData(USART1, tx_buf[i]);
//    }
//    
//    // 等待发送完成，切回接收
//    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
//    
//}

// USART1中断：接收字节到缓冲区
void USART1_IRQHandler(void) 
{
    uint8_t recv_byte = 0;
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)        
    {        
        recv_byte = USART_ReceiveData(USART1);
        
        if (rs485_rx_len == 0 && recv_byte != RS485_HEAD)
        {
            rs485_rx_len = 0; 
            USART_ClearITPendingBit(USART1, USART_IT_RXNE);
            return;
        }        
        
        if (rs485_rx_len < MAX_RS485_BUF_SIZE) 
        {
            rs485_rx_buf[rs485_rx_len++] = recv_byte;
            
        }
        else
        {
            rs485_rx_len = 0; 
            USART_ClearITPendingBit(USART1, USART_IT_RXNE);
            return;            
        }
        
        if (rs485_rx_len >= 2)    //  计算总帧长，当接收至少2字节时，获取数据长度
        {
            uint8_t data_len = rs485_rx_buf[1]; // 数据长度字段
            uint16_t total_len = data_len + 5; // 总帧长 = 数据长度 + 5

            if (total_len > MAX_RS485_BUF_SIZE || total_len < 5)
            {
                rs485_rx_len = 0; 
                USART_ClearITPendingBit(USART1, USART_IT_RXNE);
                return;
            }
           
            if (rs485_rx_len == total_len)      
            {
                rs485_rx_flag = 1; 
            }
        }
        
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}

// 485校验和：协议头到数据段所有字节和，取低8位
uint8_t rs485_calc_sum(uint8_t *buf, uint16_t len) 
{
    uint8_t sum = 0;
    for (uint16_t i = 0; i <= len; i++) {
        sum += buf[i];
    }
    return sum & 0xFF;
}

// 485响应帧并发送
void rs485_send_resp(uint8_t cmd, uint8_t *data, uint16_t data_len) 
{
    uint8_t resp_buf[64] = {0};
    uint16_t resp_len = 0;
    
    resp_buf[resp_len++] = RS485_HEAD;

    resp_buf[resp_len++] = data_len;

    resp_buf[resp_len++] = cmd;

    resp_buf[resp_len++] = DEVICE_ID;
    
    if (data_len > 0 && data != NULL) 
    {
        memcpy(&resp_buf[resp_len], data, data_len);
        resp_len += data_len;
    }
    // 校验和（协议头到数据段的和）
    resp_buf[resp_len] = rs485_calc_sum(resp_buf, resp_len - 1);
    resp_len++;
    
    RS485_SendArray(resp_buf, resp_len);
}

// 485协议解析函数
void rs485_parse_cmd(void) 
{
    // 帧合法性校验
    if (rs485_rx_len < 5)
    {
        memset(rs485_rx_buf, 0, MAX_RS485_BUF_SIZE);
        rs485_rx_len = 0; 
        return;        
    }
    if (rs485_rx_buf[0] != RS485_HEAD)
    {
        memset(rs485_rx_buf, 0, MAX_RS485_BUF_SIZE);
        rs485_rx_len = 0;
        return;
    }
    
    // 提取字段
    uint8_t data_len = rs485_rx_buf[1];    // 主→从数据长度N
    uint8_t cmd = rs485_rx_buf[2];         // 485命令码
    uint8_t recv_id = rs485_rx_buf[3];     // 目标设备ID
    uint8_t *data = &rs485_rx_buf[4];      // 数据段
    uint8_t recv_sum = rs485_rx_buf[4 + data_len];  // 接收的校验和
    uint16_t total_len = 5 + data_len;     // 总帧长=5+N
    uint32_t radar_dat;                     //转换后的雷达协议数据
    
    // 区分来源：命令字最高位为1 → 雷达转换的回复帧，不处理
    if ((cmd & 0x80) != 0) 
    {
        memset(rs485_rx_buf, 0, MAX_RS485_BUF_SIZE);
        rs485_rx_len = 0;
        return;
    }
    
    // 校验：ID、长度、校验和
    if (recv_id != DEVICE_ID || rs485_rx_len != total_len || rs485_calc_sum(rs485_rx_buf, 3 + data_len) != recv_sum)
    {
        memset(rs485_rx_buf, 0, MAX_RS485_BUF_SIZE);
        rs485_rx_len = 0;
        return;
    }        


    // 485命令→雷达命令转换
    switch (cmd) 
    {        
        case RS485_CMD_HEARTBEAT: // 心跳查询：回复雷达状态（3字节：存在、跌倒、驻留）
            {
                if (data_len == 0)
                   {   
                        has_presence_resp = 0;
                        has_fall_resp = 0;
                        has_reside_resp = 0;
                        heartbeat = 1;
                        heartbeat_timeout = 0;
                        
                        g_heartbeat_state = HEARTBEAT_SEND_PRESENCE;                      
                   }
                break;
            }
       
        case RS485_CMD_SET_SLAVE_ID: // ID设置：修改本地ID并回复
            {
                if (data_len == 1) 
                    {
                        if(data[0] == 0x00) //查询ID
                        {
                            uint8_t device[] = {DEVICE_ID};
                            rs485_send_resp(RS485_CMD_SET_SLAVE_ID | 0x80, device, 1);
                        }
                        else if(data[0] != 0x00 && data[0] < 0xFF)
                        {
                            DEVICE_ID = data[0];  // 更新设备ID
                            
                            rs485_send_resp(RS485_CMD_SET_SLAVE_ID | 0x80, data, 1);
                        }
                        else
                        {   //错误ID
                            uint8_t err_data[1] = {0xFF};
                            rs485_send_resp(RS485_CMD_SET_SLAVE_ID | 0x80, err_data, 1);
                        }
                    }
                break;
            }
       
        case RS485_CMD_SET_HEIGHT: // 高度设置：转雷达命令
            {
                if (data_len == 2) 
                    {
                        //485的2字节data → 雷达需要的uint32_t（高位在前）
                        radar_dat = ((uint32_t)data[0] << 8) | data[1];
                        Radar_SendCMD(RADAR_CTRL_INSTALL, RADAR_CMD_SET_HEIGHT, 2, radar_dat);
//                        radar_resp_flag = 1;
                    }
                break;
            }
    
        case RS485_CMD_SET_FALL_TIME: // 跌倒时间设置
            {
                if (data_len == 4) 
                    {
                        uint32_t radar_dat = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) | data[3];                        
                        Radar_SendCMD(RADAR_CTRL_FALL_TIME, RADAR_CMD_SET_FALL_TIME, 4, radar_dat);
                        //radar_resp_flag = 1;
                    }
                break;
            }
       
        case RS485_CMD_SET_RESIDE_TIME: // 驻留时长设置
            {
                if (data_len == 4) 
                    {
                        uint32_t radar_dat = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) | data[3];
                        Radar_SendCMD(RADAR_CTRL_FALL_TIME, RADAR_CMD_SET_RESIDE_TIME, 4, radar_dat);
                        // radar_resp_flag = 1;
                    }
                break;
            }

        default:
            // 未知命令：回复空数据（长度0）
            rs485_send_resp(cmd | 0x80, NULL, 0);
            break;
    }

}
void Radar_heartbeat(void)
{
    heartbeat_timeout++; 
    // 所有状态都收到或超时2秒
    if ((has_presence_resp && has_fall_resp && has_reside_resp) || (heartbeat_timeout > 100))
    {
        uint8_t resp_data[3] = {radar_presence, radar_fall, radar_reside};
        rs485_send_resp(RS485_CMD_HEARTBEAT | 0x80, resp_data, 3);
        
        // 重置标记
        heartbeat = 0;
        heartbeat_timeout = 0;
        has_presence_resp = 0;
        has_fall_resp = 0;
        has_reside_resp = 0;
        g_heartbeat_state = HEARTBEAT_IDLE; 
    } 
}

// 心跳状态机-分步发送雷达命令
void heartbeat_send(void)
{
    
    if (heartbeat == 1 && g_heartbeat_state != HEARTBEAT_IDLE)
    {
        switch(g_heartbeat_state)
        {
            case HEARTBEAT_SEND_PRESENCE:
                // 发送存在状态查询命令
                Radar_SendCMD(RADAR_CTRL_PRESENCE, RADAR_CMD_QUERY_PRESENCE, 1, 0x0F);
                g_heartbeat_state = HEARTBEAT_WAIT_PRESENCE;
                break;
            
            case HEARTBEAT_SEND_FALL:
                // 发送跌倒状态查询命令
                Radar_SendCMD(RADAR_CTRL_FALL_TIME, RADAR_CMD_FALL, 1, 0x0F);
                g_heartbeat_state = HEARTBEAT_WAIT_FALL;
                break;
            
            case HEARTBEAT_SEND_RESIDE:
                // 发送驻留状态查询命令
                Radar_SendCMD(RADAR_CTRL_FALL_TIME, RADAR_CMD_RESIDE, 1, 0x0F);
                g_heartbeat_state = HEARTBEAT_WAIT_RESIDE;
                break;
            
            default:
                break;
        }
    }    
}
