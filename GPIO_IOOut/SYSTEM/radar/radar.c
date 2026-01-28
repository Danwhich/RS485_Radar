#include "radar.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "delay.h"
#include "mh210x.h"
#include "RS485.h"

uint8_t USART2_Rx_Buf[USART2_RX_BUF_SIZE];  
uint16_t USART2_Rx_Len = 0;                 
uint8_t USART2_Rx_Flag = 0;                 
static uint8_t prev_rx_data = 0;  // 保存上一个接收的字节，用于检测连续的帧尾

static char parse_result[64];  // 解析结果缓存（存储可读状态字符串）足够存储最长状态描述

uint8_t cmd_buff[32] = {0}; // 足够容纳最大帧长度（帧头2+控制1+命令1+长度2+数据8+校验1+帧尾2=17）
uint16_t frame_len = 0;     // 最终帧总长度

// 双缓冲区
uint8_t USART2_Rx_Buf_Active[USART2_RX_BUF_SIZE];   // 自发帧缓冲区
uint8_t USART2_Rx_Buf_Response[USART2_RX_BUF_SIZE];// 回复帧缓冲区
uint16_t USART2_Rx_Len_Active = 0;
uint16_t USART2_Rx_Len_Response = 0;
uint8_t USART2_Rx_Flag_Active = 0;
uint8_t USART2_Rx_Flag_Response = 0;

Radar_State g_radar_state = RADAR_IDLE;
Heartbeat_State g_heartbeat_state = HEARTBEAT_IDLE;

uint8_t g_expect_ctrl = 0;  // 期望的回复帧控制字
uint8_t g_expect_cmd = 0;   // 期望的回复帧命令字
uint8_t g_expect_data_len = 0;   // 存储发送命令时的数据段长度
uint8_t g_has_valid_response = 0;   // 标记是否已处理过一次有效回复


uint8_t radar_presence = 0;  // 默认无人
uint8_t radar_fall = 0;      // 默认未跌倒
uint8_t radar_reside = 0;    // 默认无驻留

// 状态收集标记初始化
uint8_t has_presence_resp = 0;
uint8_t has_fall_resp = 0;
uint8_t has_reside_resp = 0;
uint8_t heartbeat = 0;


// 私有函数：检测是否是帧头（连续0x53 0x59）
static uint8_t is_frame_head(uint8_t curr, uint8_t prev)
{
    return (prev == FRAME_HEAD_1 && curr == FRAME_HEAD_2);
}

// 串口底层配置（USART2）
void Radar_Configuration(uint32_t bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    // 使能时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    
    // 配置TX引脚（PA2）
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;                 
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 配置RX引脚（PA3）
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;                  
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
    // 串口参数配置
    USART_InitStructure.USART_BaudRate = bound;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART2, &USART_InitStructure);
    USART_Cmd(USART2, ENABLE);
    
    // 使能接收中断
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    
    // 配置中断优先级
    NVIC_InitStructure.NVIC_IRQChannel                    = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
}

// 串口2发送给雷达指定长度的字节数组
void Radar_Send(u16 len,u8 * data)
{	
	uint32_t i;
	
	for(i = 0; i < len; i++)
	{
		while(!USART_GetFlagStatus(USART2,USART_FLAG_TXE));
		USART_SendData(USART2, *data++);
	}
}

/**
 * @brief 构造并发送雷达命令帧
 * @param ctrl 控制字（如0x80：人体存在、0x83：跌倒检测）
 * @param cmd  命令字（如0x01：有人/无人状态查询、0x02：运动状态查询）
 * @param len  数据段长度（字节数，范围1~8，避免数组越界）
 * @param dat  数据段内容（按高位到低位填充到帧数据区）
 * 帧结构：| 0x53 0x59 | ctrl | cmd | 0x00 len | 数据段(len字节) | 校验和 | 0x54 0x43 |
 *         |  帧头(2)  |  1   |  1  | 数据长度(2) |   len字节    |   1    |  帧尾(2)  |
 */
void Radar_SendCMD(u8 ctrl, u8 cmd, u8 len, u32 dat)
{	
    // 防护：数据长度限制（避免数组越界，根据实际需求调整最大len）
//    if (len == 0 || len > 8) 
//    {
//        strcpy(parse_result, "Send CMD: Invalid data length");
//        return;
//    }
    // 下发命令前，标记等待回复的状态和期望的控制字/命令字
    g_radar_state = RADAR_WAIT_RESPONSE;
    g_expect_ctrl = ctrl;
    g_expect_cmd = cmd;
    g_expect_data_len = len; 
    
    uint8_t check_sum = 0;      // 校验和（帧头到数据段的累加和）
    frame_len = 0;             //避免帧长度累加错误

    
    cmd_buff[frame_len++] = FRAME_HEAD_1; // 0x53  frame_len=0
    cmd_buff[frame_len++] = FRAME_HEAD_2; // 0x59  frame_len=1

    
    cmd_buff[frame_len++] = ctrl;		//frame_len=2
    cmd_buff[frame_len++] = cmd;		//frame_len=3

    
    cmd_buff[frame_len++] = 0x00;       //frame_len=4
    cmd_buff[frame_len++] = len;        //frame_len=5

    
    for (uint8_t i = 0; i < len; i++)
    {
        uint8_t shift = (len - 1 - i) * 8; // 计算位移（高位在前）
        cmd_buff[frame_len++] = (dat >> shift) & 0xFF;
    }																										//frame_len=5+len

    
    for (uint16_t i = 0; i < frame_len; i++)
    {
        check_sum += cmd_buff[i];
    }
    cmd_buff[frame_len++] = check_sum;				//frame_len=6+len

    
    cmd_buff[frame_len++] = FRAME_TAIL_1;			//frame_len=7+len
    cmd_buff[frame_len++] = FRAME_TAIL_2;			//frame_len=8+len

    
    Radar_Send(frame_len, cmd_buff);				//frame_len=9+len

}


// USART2中断服务函数
void USART2_IRQHandler(void)
{
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        uint8_t rx_data = USART_ReceiveData(USART2);

        uint8_t* rx_buf;
        uint16_t* rx_len;
        uint8_t* rx_flag;
        //选择要操作的缓冲区
        if (g_radar_state == RADAR_WAIT_RESPONSE)
        {
            rx_buf = USART2_Rx_Buf_Response;
            rx_len = &USART2_Rx_Len_Response;
            rx_flag = &USART2_Rx_Flag_Response;
        }
        else
        {
            rx_buf = USART2_Rx_Buf_Active;
            rx_len = &USART2_Rx_Len_Active;
            rx_flag = &USART2_Rx_Flag_Active;
        }     
        
        // 如果已有完成帧未处理，直接丢弃新数据（避免拼接）
        if (*rx_flag == 1) 
        {
            prev_rx_data = 0;
            USART_ClearITPendingBit(USART2, USART_IT_RXNE);
            return;
        }
        
        if (is_frame_head(rx_data, prev_rx_data))
        {
            // 重置缓冲区，保留帧头
            *rx_len = 2; 
            rx_buf[0] = FRAME_HEAD_1;
            rx_buf[1] = FRAME_HEAD_2;
            prev_rx_data = rx_data;
            USART_ClearITPendingBit(USART2, USART_IT_RXNE);
            return;
        }
        
        if (*rx_len >= USART2_RX_BUF_SIZE)
        {
            *rx_len = 0;
            prev_rx_data = 0;
            memset(rx_buf, 0, USART2_RX_BUF_SIZE);
            USART_ClearITPendingBit(USART2, USART_IT_RXNE);
            return;
        }
        
        if (rx_data == FRAME_HEAD_1)
        {
            prev_rx_data = rx_data;
            USART_ClearITPendingBit(USART2, USART_IT_RXNE);
            return;
        }
        
        rx_buf[*rx_len] = rx_data;
        (*rx_len)++;

        if (rx_data == FRAME_TAIL_2 && prev_rx_data == FRAME_TAIL_1)
        {
            // 校验帧头合法性
            if (*rx_len >= 2 && rx_buf[0] == FRAME_HEAD_1 && rx_buf[1] == FRAME_HEAD_2)
            {
                *rx_flag = 1; 
                prev_rx_data = 0;   
            }
        }
        else
        {
            prev_rx_data = rx_data; // 更新上一字节
        }
        
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}


// 重构后：重置所有缓冲区,自发帧+回复帧
void Radar_ResetRxState(void)
{
    // 1. 重置自发帧缓冲区
//    USART2_Rx_Flag_Active = 0;
//    USART2_Rx_Len_Active = 0;
//    memset(USART2_Rx_Buf_Active, 0, USART2_RX_BUF_SIZE);
    
    // 2. 重置回复帧缓冲区
    USART2_Rx_Flag_Response = 0;
    USART2_Rx_Len_Response = 0;
    memset(USART2_Rx_Buf_Response, 0, USART2_RX_BUF_SIZE);
    
    // 3. 重置帧检测的静态变量（关键，避免影响下一次帧接收）
    prev_rx_data = 0;
}

// USART2发送单个字节
void Radar_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET); 
    USART_SendData(USART2, data);
    Delay_Us(50); 
}

// USART2发送数组
void Radar_SendArray(uint8_t *arr, uint16_t len)
{
    uint16_t i;
    for (i = 0; i < len; i++)
    {
        Radar_SendByte(arr[i]);
    }
    Delay_Ms(5);
}

// 发送字符串（适配USART2，带换行）
void Radar_SendString(const char* str)
{
    if (str == NULL) return;
    uint16_t len = strlen(str);
    for (uint16_t i = 0; i < len; i++)
    {
        Radar_SendByte(str[i]);
    }
//    Radar_SendByte('\r');  // 回车
//    Radar_SendByte('\n');  // 换行
    Delay_Ms(5);            // 帧间延时，避免刷屏
}

// 校验回复帧
uint8_t Radar_CheckValidResponse(void)
{
    // 若已处理过有效回复，直接返回无效（确保仅回复一次）
    if (g_has_valid_response == 1)
        return 0;

    // 基础帧长度校验（最小长度=帧头2+控制1+命令1+长度2+数据N+校验1+帧尾2）
    uint16_t min_frame_len = 8 + g_expect_data_len; // 8=固定段长度，N=动态数据长度
    if (USART2_Rx_Len_Response < min_frame_len) 
    {
        return 0;
    }

    // 帧头/帧尾合法性校验
    if (USART2_Rx_Buf_Response[0] != FRAME_HEAD_1 || 
        USART2_Rx_Buf_Response[1] != FRAME_HEAD_2 ||
        USART2_Rx_Buf_Response[USART2_Rx_Len_Response-2] != FRAME_TAIL_1 ||
        USART2_Rx_Buf_Response[USART2_Rx_Len_Response-1] != FRAME_TAIL_2) 
    {
        return 0;
    }

    // 控制字/命令字匹配（和发送的一致）
    if (USART2_Rx_Buf_Response[2] != g_expect_ctrl || 
        USART2_Rx_Buf_Response[3] != g_expect_cmd) 
    {
        return 0;
    }

    // 动态数据长度校验（替代原固定0x01）
    // 回复帧的长度字段 = 第4字节(高)+第5字节(低)，这里高字节固定0，取低字节
    uint8_t recv_data_len = USART2_Rx_Buf_Response[5];
    if (recv_data_len != g_expect_data_len) 
    {
        return 0;
    }

    // 所有校验通过，标记已处理有效回复
    g_has_valid_response = 1;
//    RS485_SendByte(0x66);
    return 1;
}

/**
 * @brief  将雷达回复帧转换为485协议回复帧并发送
 * @param  radar_resp_buf 雷达回复帧缓冲区（即USART2_Rx_Buf_Response）
 * @param  resp_buf_len   雷达回复帧缓冲区实际长度,合法性校验
 * @retval uint8_t        0=转换/发送失败，1=成功
 */
uint8_t radar_resp_to_485_resp(uint8_t *radar_resp_buf, uint16_t resp_buf_len)
{
    // 至少需7字节：帧头2+ctrl1+cmd1+数据长度2+数据段1
    if (radar_resp_buf == NULL || resp_buf_len < 7) {
        return 0;  
    }

    uint8_t radar_ctrl = radar_resp_buf[2];   // 雷达控制字
    uint8_t radar_cmd  = radar_resp_buf[3];   // 雷达命令字
    uint8_t data_len   = radar_resp_buf[5];   // 雷达数据段长度（低字节）
    uint8_t* radar_data = &radar_resp_buf[6]; // 雷达数据段起始地址

    // 校验数据段长度：避免越界（总长度 >= 6 + 数据长度）
    if ((6 + data_len) > resp_buf_len) 
    {
        return 0;  // 数据段长度超出缓冲区，返回失败
    }

    // 雷达命令 → 485命令映射
    uint8_t rs485_cmd = 0;
    switch(radar_ctrl)
    {
        case RADAR_CTRL_PRESENCE:           //存在状态
            if (radar_cmd == RADAR_CMD_QUERY_PRESENCE)
            {
//                RS485_SendByte(0x66);
                radar_presence = radar_data[0];
                has_presence_resp = 1;
                 g_heartbeat_state = HEARTBEAT_SEND_FALL;
                
            }
            break;   
            
        case RADAR_CTRL_INSTALL:    // 高度设置回复
            if (radar_cmd == RADAR_CMD_SET_HEIGHT) 
            {
                rs485_cmd = RS485_CMD_SET_HEIGHT;
                rs485_send_resp(rs485_cmd | 0x80, radar_data, data_len); 
            }
            break;
            
        case RADAR_CTRL_FALL_TIME:
            if(radar_cmd == RADAR_CMD_FALL) //跌倒状态
            {
                radar_fall = radar_data[0];
                has_fall_resp = 1;
                g_heartbeat_state = HEARTBEAT_SEND_RESIDE;
            }
            else if(radar_cmd == RADAR_CMD_RESIDE)  //驻留状态
            {
                radar_reside = radar_data[0];
                has_reside_resp = 1;
                g_heartbeat_state = HEARTBEAT_IDLE;                 
            }
            else if(radar_cmd == RADAR_CMD_SET_FALL_TIME)   //设置跌倒时长
            {
                rs485_cmd = RS485_CMD_SET_FALL_TIME;
                rs485_send_resp(rs485_cmd | 0x80, radar_data, data_len);
            }
            else if(radar_cmd == RADAR_CMD_SET_RESIDE_TIME) //设置驻留时长
            {
                rs485_cmd = RS485_CMD_SET_RESIDE_TIME;
                rs485_send_resp(rs485_cmd | 0x80, radar_data, data_len);
            }
            break;
                
        default:
            return 0;
    }
    
    return 0;  
}

// 解析雷达帧数据为可读状态
//void Radar_Frame_Parse(void)
//{
//    // 1. 校验帧头合法性（双重保障）
//    if (USART2_Rx_Buf[0] != FRAME_HEAD_1 || USART2_Rx_Buf[1] != FRAME_HEAD_2)
//    {
//        strcpy(parse_result, "Invalid frame: Wrong frame header");
//        return;
//    }

//    // 2. 提取帧关键字段
//    uint8_t ctrl = USART2_Rx_Buf[2];    // 控制字
//    uint8_t cmd = USART2_Rx_Buf[3];     // 命令字
//    uint16_t data_len = (USART2_Rx_Buf[4] << 8) | USART2_Rx_Buf[5];  // 数据长度 
//    uint8_t* data = &USART2_Rx_Buf[6];  // 数据起始地址

//    // 3. 根据控制字+命令字解析状态（参考公司代码switch-case结构）
//    switch (ctrl)
//    {
//        // 人体存在相关功能（控制字0x80）
//        case 0x80:
//            switch (cmd)
//            {
//                case 0x01:  // 有人/无人状态
//                    if (data_len >= 1)
//                    {
//                        if (data[0] == 0x01)
//													strcpy(parse_result, "Stutas: Person detected");					//状态：有人
//                        else if (data[0] == 0x00)
//                            strcpy(parse_result, "Stutas: No person detected");			//状态：无人
//                        else
//                            sprintf(parse_result, "Stutas: Unknown (0x%02X)", data[0]);//状态：未知
//                    }
//                    else
//                        strcpy(parse_result, "Human presence: Wrong data length");//人体存在：数据长度错误
//                    break;

//                case 0x02:  // 运动状态（静止/活跃）
//                    if (data_len >= 1)
//                    {
//                        if (data[0] == 0x01)
//                            strcpy(parse_result, "Motion status: Stationary");	//运动状态：静止
//                        else if (data[0] == 0x02)
//                            strcpy(parse_result, "Motion status: Active");			//运动状态：活跃
//                        else if (data[0] == 0x00)
//                            strcpy(parse_result, "Motion status: None");				//运动状态：无
//                        else
//                            sprintf(parse_result, "Motion status: Unknown (0x%02X)", data[0]);//运动状态：未知
//                    }
//                    else
//                        strcpy(parse_result, "Motion status: Wrong data length");	//运动状态：数据长度错误
//                    break;
//								case 0x03:
//									 if (data_len >= 1)
//									 {
//											  // UART2_Cmd2 对应 data[0]（体动参数值）
//                        uint8_t motion_param = data[0];
//                        // 打印体动参数数值（参考你的sprintf(cdat,"%d",UART2_Cmd2)逻辑）
//                        sprintf(parse_result, "Motion param: Active report - %d", motion_param);
//									 }
//									 else
//										 strcpy(parse_result, "Motion param: Wrong data length");
//									 break;

//                default:
//                    sprintf(parse_result, "Control byte 0x80: Unknown command 0x%02X", cmd);//控制字0x80：未知命令字
//                    break;
//            }
//            break;

//        // 跌倒检测相关功能（控制字0x83）
//        case 0x83:
//            switch (cmd)
//            {
//                case 0x01:  // 跌倒状态
//                    if (data_len >= 1)
//                    {
//                        if (data[0] == 0x01)
//                            strcpy(parse_result, "Alarm: Fall detected");			//报警：跌倒
//                        else if (data[0] == 0x00)
//                            strcpy(parse_result, "Fall status: No fall detected");//跌倒状态：未跌倒
//                        else
//                            sprintf(parse_result, "Fall status: Unknown (0x%02X)", data[0]);//跌倒状态：未知
//                    }
//                    else
//                        strcpy(parse_result, "Fall detection: Wrong data length");//跌倒检测：数据长度错误
//                    break;

//                case 0x05:  // 静止驻留状态
//                    if (data_len >= 1)
//                    {
//                        if (data[0] == 0x01)
//                            strcpy(parse_result, "Alarm: Stationary dwell detected");//报警：静止驻留
//                        else if (data[0] == 0x00)
//                            strcpy(parse_result, "Dwell status: None");							//驻留状态：无
//                        else
//                            sprintf(parse_result, "Dwell status: Unknown (0x%02X)", data[0]);//驻留状态：未知
//                    }
//                    else
//                        strcpy(parse_result, "Dwell detection: Wrong data length");//驻留检测：数据长度错误
//                    break;

//                default:
//                    sprintf(parse_result, "Control byte 0x83: Unknown command 0x%02X", cmd);//控制字0x83：未知命令字
//                    break;
//            }
//            break;

//        // 其他控制字（暂不解析，可扩展）
//        default:
//            sprintf(parse_result, "Unparsed: Control byte 0x%02X, Command 0x%02X", ctrl, cmd);//未解析：控制字，命令字
//            break;
//    }
//}

//获取解析结果的函数
const char* Radar_GetParseResult(void)
{
    return parse_result; // 返回静态缓冲区的指针（只读）
}

