#ifndef __COMMAND_H
#define __COMMAND_H

#include "main.h"

// I2C 操作超时(ms)
#define I2C_TIMEOUT_MS 100

// 串口接收状态机
typedef enum {
    RX_WAIT_HEAD0 = 0,
    RX_WAIT_HEAD1,
    RX_WAIT_CMD,
    RX_WAIT_BODY,
} rx_state_t;

// 从机寄存器地址
#define REG_CONN_STATUS 0x11
#define REG_RUN_CTRL    0x12
#define REG_SET_SPEED   0x13

// 连接状态寄存器应答值(4字节, 大端序 FF FF FF FF)
#define CONN_OK_VALUE   0xFFFFFFFFu

// 运行控制寄存器值(4字节, 大端序 FF FF FF FF 启动, 00 00 00 00 停止)
#define RUN_START       0xFFFFFFFFu
#define RUN_STOP        0x00000000u

// 处理命令函数
void Cmd_Store_Addr(const uint8_t *buf, uint8_t len);
void Cmd_Check_Conn(const uint8_t *buf, uint8_t len);
void Cmd_Set_Run(const uint8_t *buf, uint8_t len);
void Cmd_Set_Param(const uint8_t *buf, uint8_t len);
void Cmd_Set_Speed(const uint8_t *buf, uint8_t len);
void Cmd_Get_Param(const uint8_t *buf, uint8_t len);

// 串口接收状态机接口
// 喂入一个接收字节, 由状态机驱动定长帧的拼装
void Rx_Feed_Byte(uint8_t b);
// 复位状态机到等待帧头状态
void Rx_Reset_State(void);
// 查询是否已收满一帧完整命令
uint8_t Rx_Is_Cmd_Ready(void);
// 清除命令就绪标志
void Rx_Clear_Cmd_Ready(void);

#endif /* __COMMAND_H */
