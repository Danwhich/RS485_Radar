#ifndef __RADAR_H__
#define __RADAR_H__

#include 	"mh210x.h"
#include <stdint.h>
#include <string.h>  

// 串口接收缓冲区大小定义
#define USART2_RX_BUF_SIZE 128  

// 帧头/帧尾定义
#define FRAME_HEAD_1 0x53
#define FRAME_HEAD_2 0x59
#define FRAME_TAIL_1 0x54
#define FRAME_TAIL_2 0x43

//雷达协议ctrl
#define RADAR_CTRL_PRESENCE     0x80       //存在状态
#define RADAR_CTRL_INSTALL      0x06    // 高度设置
#define RADAR_CTRL_FALL_TIME    0x83    // 跌倒状态/驻留状态/跌倒时长/驻留时长设置
//#define RADAR_CTRL_STATUS_QUERY 0x01    // 状态查询控制（心跳/存在状态）

// 雷达协议cmd
#define RADAR_CMD_QUERY_PRESENCE      0x81        //存在状态
#define RADAR_CMD_FALL              0x81       //跌倒状态
#define RADAR_CMD_RESIDE            0x85       //驻留状态
#define RADAR_CMD_SET_HEIGHT        0x02    // 设置高度
#define RADAR_CMD_SET_FALL_TIME     0x0C    // 设置跌倒判定时间
#define RADAR_CMD_SET_RESIDE_TIME   0x0A  // 设置驻留判定时间
//#define RADAR_CMD_QUERY_STATUS  0x01    // 查询雷达状态（存在/跌倒/驻留）

// 全局接收缓冲区（对外声明，如需严格封装可改为静态并提供访问接口）
extern uint8_t USART2_Rx_Buf[USART2_RX_BUF_SIZE];  
extern uint16_t USART2_Rx_Len;                 
extern uint8_t USART2_Rx_Flag; 

extern uint8_t USART2_Rx_Buf_Active[USART2_RX_BUF_SIZE];
extern uint8_t USART2_Rx_Buf_Response[USART2_RX_BUF_SIZE];
extern uint16_t USART2_Rx_Len_Active;
extern uint16_t USART2_Rx_Len_Response;
extern uint8_t USART2_Rx_Flag_Active;
extern uint8_t USART2_Rx_Flag_Response;
extern uint8_t g_has_valid_response;


typedef enum {
    RADAR_IDLE,          // 空闲：处理自发帧（可选忽略）
    RADAR_WAIT_RESPONSE  // 等待命令回复：仅处理对应回复帧
} Radar_State;
extern Radar_State g_radar_state;

// 心跳状态枚举
typedef enum {
    HEARTBEAT_IDLE,          // 心跳空闲
    HEARTBEAT_SEND_PRESENCE, // 待发送存在状态查询
    HEARTBEAT_WAIT_PRESENCE, // 等待存在状态回复
    HEARTBEAT_SEND_FALL,     // 待发送跌倒状态查询
    HEARTBEAT_WAIT_FALL,     // 等待跌倒状态回复
    HEARTBEAT_SEND_RESIDE,   // 待发送驻留状态查询
    HEARTBEAT_WAIT_RESIDE    // 等待驻留状态回复
} Heartbeat_State;
extern Heartbeat_State g_heartbeat_state;

extern uint8_t g_expect_ctrl;  // 期望的回复帧控制字
extern uint8_t g_expect_cmd;   // 期望的回复帧命令字

extern uint8_t cmd_buff[32];
extern uint16_t frame_len;     // 最终帧总长度

extern uint8_t radar_presence; 
extern uint8_t radar_fall; 
extern uint8_t radar_reside;

extern uint8_t has_presence_resp;
extern uint8_t has_fall_resp;
extern uint8_t has_reside_resp;
extern uint8_t heartbeat;


// 函数声明
void Radar_Configuration(uint32_t bound);
void Radar_SendByte(uint8_t data);
void Radar_SendArray(uint8_t *arr, uint16_t len);
void USART2_IRQHandler(void);
void Radar_ResetRxState(void);
void Radar_Frame_Parse(void);
void Radar_SendString(const char* str);
void Radar_Send(u16 len,u8 * data);
void Radar_SendCMD(u8 ctrl, u8 cmd, u8 len, u32 dat);
const char* Radar_GetParseResult(void);    //获取解析结果的函数声明
uint8_t Radar_CheckValidResponse(void);
uint8_t radar_resp_to_485_resp(uint8_t *radar_resp_buf, uint16_t resp_buf_len);


#endif // __RADAR_H__

