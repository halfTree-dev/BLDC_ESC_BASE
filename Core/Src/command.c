#include "command.h"
#include "app.h"
#include <string.h>

extern UART_HandleTypeDef huart1;
extern I2C_HandleTypeDef hi2c3;

// 从机 I2C 地址
i2c_address_t i2c_addr = {0};

extern command_t command;
// 串口接收状态机内部状态
static volatile uint8_t cmd_ready = 0;
static volatile rx_state_t rx_state = RX_WAIT_HEAD0;
static volatile uint8_t rx_expected = 0;

// 根据命令字节返回该命令的预期帧长度(含帧头/命令/载荷/帧尾)
static uint8_t Rx_Expected_Len(uint8_t cmd) {
    switch (cmd) {
        case CMD_STORE_ADDR: return 10;
        case CMD_CHECK_CONN: return 5;
        case CMD_SET_RUN:    return 6;
        case CMD_SET_PARAM:  return 10;
        case CMD_SET_SPEED:  return 9;
        case CMD_GET_PARAM:  return 6;
        default:             return 0;
    }
}

void Rx_Reset_State(void) {
    rx_state = RX_WAIT_HEAD0;
    rx_expected = 0;
}

uint8_t Rx_Is_Cmd_Ready(void) {
    return cmd_ready;
}

void Rx_Clear_Cmd_Ready(void) {
    cmd_ready = 0;
}

// 串口接收状态机: 逐字节驱动定长命令帧的接收
void Rx_Feed_Byte(uint8_t b) {
    switch (rx_state) {

        case RX_WAIT_HEAD0:
            if (b == FRAME_HEAD0) {
                command.rx_buf[0] = b;
                command.rx_len = 1;
                rx_state = RX_WAIT_HEAD1;
            }
            break;

        case RX_WAIT_HEAD1:
            if (b == FRAME_HEAD1) {
                command.rx_buf[1] = b;
                command.rx_len = 2;
                rx_state = RX_WAIT_CMD;
            } else if (b == FRAME_HEAD0) {
                command.rx_buf[0] = b;
                command.rx_len = 1;
            } else {
                command.rx_len = 0;
                rx_state = RX_WAIT_HEAD0;
            }
            break;

        case RX_WAIT_CMD: {
            uint8_t expected = Rx_Expected_Len(b);
            if (expected == 0) {
                if (b == FRAME_HEAD0) {
                    command.rx_buf[0] = b;
                    command.rx_len = 1;
                    rx_state = RX_WAIT_HEAD1;
                } else {
                    command.rx_len = 0;
                    rx_state = RX_WAIT_HEAD0;
                }
                break;
            }
            command.rx_buf[2] = b;
            command.rx_len = 3;
            rx_expected = expected;
            rx_state = RX_WAIT_BODY;
            break;
        }

        case RX_WAIT_BODY: {
            uint8_t idx = command.rx_len;
            command.rx_buf[idx] = b;
            command.rx_len = (uint8_t)(idx + 1);

            if (command.rx_len < rx_expected) {
                break;
            }
            if (b == FRAME_TAIL) {
                // 一帧完整就绪, 置位标志交主循环处理。
                rx_state = RX_WAIT_HEAD0;
                rx_expected = 0;
                cmd_ready = 1;
            } else {
                command.rx_len = 0;
                rx_state = RX_WAIT_HEAD0;
                rx_expected = 0;
            }
            break;
        }

        default:
            command.rx_len = 0;
            rx_state = RX_WAIT_HEAD0;
            rx_expected = 0;
            break;
    }
}

static uint8_t _Get_Driver_Addr(uint8_t pos) {
    switch (pos) {
        case DRIVER1: return i2c_addr.driver1_addr;
        case DRIVER2: return i2c_addr.driver2_addr;
        case DRIVER3: return i2c_addr.driver3_addr;
        case DRIVER4: return i2c_addr.driver4_addr;
        case DRIVER5: return i2c_addr.driver5_addr;
        case DRIVER6: return i2c_addr.driver6_addr;
        default:      return 0;
    }
}

// 将参数类型映射为对应的寄存器地址(母线电压/相电阻/相电感/极对数)，未匹配的参数为 00
static uint8_t _Param_Type_To_Reg(uint8_t ptype) {
    switch (ptype) {
        case PARAM_BUS_VOLT:   return PARAM_BUS_VOLT;
        case PARAM_PHASE_R:    return PARAM_PHASE_R;
        case PARAM_PHASE_L:    return PARAM_PHASE_L;
        case PARAM_POLE_PAIRS: return PARAM_POLE_PAIRS;
        default:               return 0;
    }
}

// 写从机寄存器(寄存器寻址, 多字节大端序), 返回 HAL 状态
static HAL_StatusTypeDef _I2C_Write_Reg(uint8_t addr, uint8_t reg,
                                         const uint8_t *data, uint16_t size) {
    // STM32 HAL 的 I2C 地址为 7 位左移 1 位
    return HAL_I2C_Mem_Write(&hi2c3, (uint16_t)(addr << 1), reg,
                             I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)data, size, I2C_TIMEOUT_MS);
}

// 读从机寄存器(寄存器寻址, 多字节大端序), 返回 HAL 状态
static HAL_StatusTypeDef _I2C_Read_Reg(uint8_t addr, uint8_t reg,
                                        uint8_t *data, uint16_t size) {
    return HAL_I2C_Mem_Read(&hi2c3, (uint16_t)(addr << 1), reg,
                            I2C_MEMADD_SIZE_8BIT,
                            data, size, I2C_TIMEOUT_MS);
}

// 以下是命令实现

// 底板储存从机的各个 I2C 地址
void Cmd_Store_Addr(const uint8_t *buf, uint8_t len) {
    if (len < 3 + 6) return;
    i2c_addr.driver1_addr = buf[3];
    i2c_addr.driver2_addr = buf[4];
    i2c_addr.driver3_addr = buf[5];
    i2c_addr.driver4_addr = buf[6];
    i2c_addr.driver5_addr = buf[7];
    i2c_addr.driver6_addr = buf[8];

    uint8_t rsp[11];
    rsp[0] = FRAME_RSP_HEAD0;
    rsp[1] = FRAME_RSP_HEAD1;
    rsp[2] = CMD_STORE_ADDR;
    memcpy(&rsp[3], &buf[3], 6);
    rsp[9] = STATUS_OK;
    rsp[10] = FRAME_TAIL;
    HAL_UART_Transmit(&huart1, rsp, 11, HAL_MAX_DELAY);
}

// 底板检查从设备是否连接正常
void Cmd_Check_Conn(const uint8_t *buf, uint8_t len) {
    if (len < 3 + 1) return;
    uint8_t pos = buf[3];
    uint8_t connected = STATUS_FAIL;
    if (pos >= DRIVER1 && pos <= DRIVER6) {
        uint8_t addr = _Get_Driver_Addr(pos);
        // 读取从机连接状态寄存器(4字节), 返回值应为 FF FF FF FF, 否则认为异常
        if (addr != 0) {
            uint8_t conn_be[4] = {0};
            HAL_StatusTypeDef st = _I2C_Read_Reg(addr, REG_CONN_STATUS,
                                                 conn_be, 4);
            if (st == HAL_OK &&
                conn_be[0] == (uint8_t)(CONN_OK_VALUE >> 24) &&
                conn_be[1] == (uint8_t)(CONN_OK_VALUE >> 16) &&
                conn_be[2] == (uint8_t)(CONN_OK_VALUE >> 8) &&
                conn_be[3] == (uint8_t)(CONN_OK_VALUE)) {
                connected = STATUS_OK;
            }
        }
    }
    /* 响应: 0E 27 02 <pos> <connected> 0A */
    uint8_t rsp[6];
    rsp[0] = FRAME_RSP_HEAD0;
    rsp[1] = FRAME_RSP_HEAD1;
    rsp[2] = CMD_CHECK_CONN;
    rsp[3] = pos;
    rsp[4] = connected;
    rsp[5] = FRAME_TAIL;
    HAL_UART_Transmit(&huart1, rsp, 6, HAL_MAX_DELAY);
}

// 底板设置指定电机驱动芯片启动与停止
void Cmd_Set_Run(const uint8_t *buf, uint8_t len) {
    if (len < 3 + 2) return;
    uint8_t pos    = buf[3];
    uint8_t run    = buf[4];
    uint8_t status = STATUS_FAIL;
    if (pos >= DRIVER1 && pos <= DRIVER6) {
        uint8_t addr = _Get_Driver_Addr(pos);
        if (addr != 0) {
            // 写运行控制寄存器(4字节): FF FF FF FF 启动, 00 00 00 00 停止
            uint32_t run_val = (run != 0) ? RUN_START : RUN_STOP;
            uint8_t be[4];
            be[0] = (uint8_t)(run_val >> 24);
            be[1] = (uint8_t)(run_val >> 16);
            be[2] = (uint8_t)(run_val >> 8);
            be[3] = (uint8_t)(run_val);
            if (_I2C_Write_Reg(addr, REG_RUN_CTRL, be, 4) == HAL_OK) {
                status = STATUS_OK;
            }
        }
    }
    uint8_t rsp[7];
    rsp[0] = FRAME_RSP_HEAD0;
    rsp[1] = FRAME_RSP_HEAD1;
    rsp[2] = CMD_SET_RUN;
    rsp[3] = pos;
    rsp[4] = run;
    rsp[5] = status;
    rsp[6] = FRAME_TAIL;
    HAL_UART_Transmit(&huart1, rsp, 7, HAL_MAX_DELAY);
}

// 底板接受命令，设置指定电机电机参数
void Cmd_Set_Param(const uint8_t *buf, uint8_t len) {
    if (len < 3 + 1 + 1 + 4) return;
    uint8_t pos   = buf[3];
    uint8_t ptype = buf[4];
    uint32_t raw = ((uint32_t)buf[5] << 24) |
                   ((uint32_t)buf[6] << 16) |
                   ((uint32_t)buf[7] << 8)  |
                   ((uint32_t)buf[8]);
    uint8_t status = STATUS_FAIL;
    if (pos >= DRIVER1 && pos <= DRIVER6) {
        uint8_t addr = _Get_Driver_Addr(pos);
        uint8_t reg = _Param_Type_To_Reg(ptype);
        if (addr != 0 && reg != 0) {
            // 大端序写入 4 字节 float 参数
            uint8_t be[4];
            be[0] = (uint8_t)(raw >> 24);
            be[1] = (uint8_t)(raw >> 16);
            be[2] = (uint8_t)(raw >> 8);
            be[3] = (uint8_t)(raw);
            if (_I2C_Write_Reg(addr, reg, be, 4) == HAL_OK) {
                status = STATUS_OK;
            }
        }
    }
    uint8_t rsp[11];
    rsp[0] = FRAME_RSP_HEAD0;
    rsp[1] = FRAME_RSP_HEAD1;
    rsp[2] = CMD_SET_PARAM;
    rsp[3] = pos;
    rsp[4] = ptype;
    rsp[5] = (uint8_t)(raw >> 24);
    rsp[6] = (uint8_t)(raw >> 16);
    rsp[7] = (uint8_t)(raw >> 8);
    rsp[8] = (uint8_t)(raw);
    rsp[9] = status;
    rsp[10] = FRAME_TAIL;
    HAL_UART_Transmit(&huart1, rsp, 11, HAL_MAX_DELAY);
}

// 底板接受命令，设置指定电机转速
void Cmd_Set_Speed(const uint8_t *buf, uint8_t len) {
    if (len < 3 + 1 + 4) return;
    uint8_t pos  = buf[3];
    uint32_t raw = ((uint32_t)buf[4] << 24) |
                   ((uint32_t)buf[5] << 16) |
                   ((uint32_t)buf[6] << 8)  |
                   ((uint32_t)buf[7]);
    uint8_t status = STATUS_FAIL;
    if (pos >= DRIVER1 && pos <= DRIVER6) {
        uint8_t addr = _Get_Driver_Addr(pos);
        if (addr != 0) {
            // 大端序写入 4 字节转速到设置转速寄存器
            uint8_t be[4];
            be[0] = (uint8_t)(raw >> 24);
            be[1] = (uint8_t)(raw >> 16);
            be[2] = (uint8_t)(raw >> 8);
            be[3] = (uint8_t)(raw);
            if (_I2C_Write_Reg(addr, REG_SET_SPEED, be, 4) == HAL_OK) {
                status = STATUS_OK;
            }
        }
    }
    uint8_t rsp[10];
    rsp[0] = FRAME_RSP_HEAD0;
    rsp[1] = FRAME_RSP_HEAD1;
    rsp[2] = CMD_SET_SPEED;
    rsp[3] = pos;
    rsp[4] = (uint8_t)(raw >> 24);
    rsp[5] = (uint8_t)(raw >> 16);
    rsp[6] = (uint8_t)(raw >> 8);
    rsp[7] = (uint8_t)(raw);
    rsp[8] = status;
    rsp[9] = FRAME_TAIL;
    HAL_UART_Transmit(&huart1, rsp, 10, HAL_MAX_DELAY);
}

// 底板接受命令，指定电机驱动板返回设置参数
void Cmd_Get_Param(const uint8_t *buf, uint8_t len) {
    if (len < 3 + 1 + 1) return;
    uint8_t pos   = buf[3];
    uint8_t ptype = buf[4];
    uint32_t raw = 0;
    if (pos >= DRIVER1 && pos <= DRIVER6) {
        uint8_t addr = _Get_Driver_Addr(pos);
        uint8_t reg = _Param_Type_To_Reg(ptype);
        if (addr != 0 && reg != 0) {
            // 大端序读取 4 字节 float 参数
            uint8_t be[4] = {0};
            if (_I2C_Read_Reg(addr, reg, be, 4) == HAL_OK) {
                raw = ((uint32_t)be[0] << 24) | 
                      ((uint32_t)be[1] << 16) |
                      ((uint32_t)be[2] << 8)  |
                      ((uint32_t)be[3]);
            }
        }
    }
    uint8_t rsp[10];
    rsp[0] = FRAME_RSP_HEAD0;
    rsp[1] = FRAME_RSP_HEAD1;
    rsp[2] = CMD_GET_PARAM;
    rsp[3] = pos;
    rsp[4] = ptype;
    rsp[5] = (uint8_t)(raw >> 24);
    rsp[6] = (uint8_t)(raw >> 16);
    rsp[7] = (uint8_t)(raw >> 8);
    rsp[8] = (uint8_t)(raw);
    rsp[9] = FRAME_TAIL;
    HAL_UART_Transmit(&huart1, rsp, 10, HAL_MAX_DELAY);
}
