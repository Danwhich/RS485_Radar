#ifndef __RS485_H__
#define __RS485_H__

#include <stdint.h>
#include <string.h> 


#define RS485_HEAD          0xFE        // 485固定协议头（仅1字节）       
#define MAX_RS485_BUF_SIZE 64          // 485缓冲区大小


// 485协议命令码（对应主机功能需求）
#define RS485_CMD_HEARTBEAT    0x01    // 心跳包查询
#define RS485_CMD_SET_SLAVE_ID 0x02    // 设置从机ID
#define RS485_CMD_SET_HEIGHT   0x03    // 设置雷达高度
#define RS485_CMD_SET_FALL_TIME 0x04   // 设置跌倒时长
#define RS485_CMD_SET_RESIDE_TIME 0x05   // 设置驻留时长


extern uint8_t DEVICE_ID;           // 从机默认ID（可通过485命令修改）

extern uint8_t rs485_rx_buf[MAX_RS485_BUF_SIZE];
extern uint16_t rs485_rx_len;
extern uint8_t rs485_rx_flag;
extern uint32_t rs485_rx_tick;

extern uint8_t radar_resp_flag;
extern uint32_t heartbeat_timeout;

void RS485_Configuration(uint32_t bound);
void RS485_SendByte(uint8_t data);
void RS485_SendArray(uint8_t *arr, uint16_t len);
void RS485_SendString(const char* str);
uint8_t rs485_calc_sum(uint8_t *buf, uint16_t len);
void rs485_parse_cmd(void);
void rs485_send_resp(uint8_t cmd, uint8_t *data, uint16_t data_len);
void Radar_heartbeat(void);
void heartbeat_send(void);

#endif
