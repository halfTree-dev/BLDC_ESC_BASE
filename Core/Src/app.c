#include "app.h"
#include "command.h"
#include <stdio.h>

extern I2C_HandleTypeDef hi2c3;
extern UART_HandleTypeDef huart1;

command_t command;
uint8_t light_toggle_counter = 0;

void App_Init() {
    HAL_GPIO_WritePin(USER_LED_OUT_GPIO_Port, USER_LED_OUT_Pin, GPIO_PIN_SET);
    HAL_UART_Receive_IT(&huart1, &command.rx_byte, 1);
    HAL_Delay(1000);
}

void App_Loop() {
    // 闪灯表明主循环正常发生
    if (light_toggle_counter > 0) {
        HAL_GPIO_TogglePin(USER_LED_OUT_GPIO_Port, USER_LED_OUT_Pin);
        light_toggle_counter -= 1;
    } else {
        HAL_GPIO_WritePin(USER_LED_OUT_GPIO_Port, USER_LED_OUT_Pin, GPIO_PIN_RESET);
    }
    HAL_Delay(50);

    // 主循环中处理串口命令
    if (Rx_Is_Cmd_Ready()) {
        Rx_Clear_Cmd_Ready();
        uint8_t len = command.rx_len;
        Process_Command(command.rx_buf, len);
        // 处理完毕后清空缓冲并复位状态机, 准备接收下一帧
        command.rx_len = 0;
        Rx_Reset_State();
    }
}

// 处理命令
void Process_Command(uint8_t *buf, uint8_t len) {
    if (len < 3) return;
    if (buf[0] != FRAME_HEAD0 || buf[1] != FRAME_HEAD1) return;
    light_toggle_counter = 10;
    switch (buf[2]) {
        case CMD_STORE_ADDR: Cmd_Store_Addr(buf, len); break;
        case CMD_CHECK_CONN: Cmd_Check_Conn(buf, len); break;
        case CMD_SET_RUN:    Cmd_Set_Run(buf, len);    break;
        case CMD_SET_PARAM:  Cmd_Set_Param(buf, len);  break;
        case CMD_SET_SPEED:  Cmd_Set_Speed(buf, len);  break;
        case CMD_GET_PARAM:  Cmd_Get_Param(buf, len);  break;
        default: break;
    }
}

// UART 接收中断
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance != USART1) {
        HAL_UART_Receive_IT(&huart1, &command.rx_byte, 1);
        return;
    }
    // 将接收字节交由状态机驱动定长命令帧的拼装
    Rx_Feed_Byte(command.rx_byte);
    HAL_UART_Receive_IT(&huart1, &command.rx_byte, 1);
}
