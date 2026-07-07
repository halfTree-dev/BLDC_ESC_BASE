#ifndef __APP_H
#define __APP_H

#include "main.h"

#define UART_COMMAND_LENGTH 128

typedef struct {
    uint8_t rx_byte;
    uint8_t rx_buf[UART_COMMAND_LENGTH];
    uint8_t rx_len;
} command_t;

#define DRIVER1 0x01
#define DRIVER2 0x02
#define DRIVER3 0x03
#define DRIVER4 0x04
#define DRIVER5 0x05
#define DRIVER6 0x06

typedef struct {
    uint8_t driver1_addr;
    uint8_t driver2_addr;
    uint8_t driver3_addr;
    uint8_t driver4_addr;
    uint8_t driver5_addr;
    uint8_t driver6_addr;
} i2c_address_t;

// 请求帧
// 请求帧第1字节 
#define FRAME_HEAD0 0x5E
// 请求帧第2字节 
#define FRAME_HEAD1 0x27
// 响应帧第1字节 
#define FRAME_RSP_HEAD0 0x0E
// 响应帧第2字节 
#define FRAME_RSP_HEAD1 0x27
// 帧尾(LF) 
#define FRAME_TAIL 0x0A


// 命令类型 
// 存储从机I2C地址 
#define CMD_STORE_ADDR 0x01
// 检查从机连接 
#define CMD_CHECK_CONN 0x02
// 启停指定电机 
#define CMD_SET_RUN 0x03
// 设置电机参数 
#define CMD_SET_PARAM 0x04
// 设置转速 
#define CMD_SET_SPEED 0x05
// 读取电机参数 
#define CMD_GET_PARAM 0x06


// 参数类型
// 母线电压 
#define PARAM_BUS_VOLT 0x01
// 电机相电阻 
#define PARAM_PHASE_R 0x02
// 电机相电感 
#define PARAM_PHASE_L 0x03
// 电机极对数 
#define PARAM_POLE_PAIRS 0x04

// 状态码 
#define STATUS_OK 0x01
#define STATUS_FAIL 0x00

void App_Init();
void App_Loop();
void Process_Command(uint8_t *buf, uint8_t len);

#endif /* __APP_H */