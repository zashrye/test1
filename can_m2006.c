#include "stm32f4xx_hal.h"
#include "can.h"
#include "usart.h"
#include <stdio.h>

// 声明错误处理函数（在main.c中，暂无内容）
extern void Error_Handler(void);

// M2006 电机参数宏定义
#define M2006_CURRENT_MIN (-10000)
#define M2006_CURRENT_MAX (10000)
#define M2006_CTRL_ID     0x200  // 控制帧 ID
#define M2006_FEEDBACK_ID 0x201  // 反馈帧 ID

/**
 * @brief 串口重定向（必须实现，否则 printf 无法输出）
 * @param ch 要发送的字符
 * @param f 文件句柄（无实际意义，兼容标准库）
 * @return 发送的字符
 */
int fputc(int ch, FILE *f)
{
    // 发送单个字符到串口1
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
    return ch;
}

/**
 * @brief 发送 M2006 电机控制指令（带错误处理+范围限制）
 * @param motor1_current 电机控制电流（自动限制在 -10000~10000）
 */
void M2006_Send_Cmd(int16_t motor1_current)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};  // 初始化数组，避免脏数据
    uint32_t TxMailbox;
		
		// 电流值范围限制（防止超出电调允许范围）
    if (motor1_current < M2006_CURRENT_MIN)
    {
        motor1_current = M2006_CURRENT_MIN;
    }
    else if (motor1_current > M2006_CURRENT_MAX)
    {
        motor1_current = M2006_CURRENT_MAX;
    }
		
		// 配置 CAN 发送帧头
    TxHeader.StdId = M2006_CTRL_ID;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.DLC = 8;                // 数据长度 8 字节

    // 把电流值拆分成高低字节
    TxData[0] = (motor1_current >> 8) & 0xFF;
    TxData[1] = motor1_current & 0xFF;
    TxData[2] = 0x00;  // 其他电机电流设为 0
    TxData[3] = 0x00;
    TxData[4] = 0x00;
    TxData[5] = 0x00;
    TxData[6] = 0x00;
    TxData[7] = 0x00;

		// 发送 CAN 帧（带错误处理）
    if (HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox) != HAL_OK)
    {
        printf("CAN Send Failed! Current: %d\r\n", motor1_current);
        Error_Handler();  // 发送失败时触发错误处理
    }
}

/**
 * @brief CAN RX FIFO0 中断回调函数（带鲁棒性校验）
 * @param hcan CAN 句柄
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	  // 仅处理 CAN1 的中断（防止多 CAN 外设干扰）
    if (hcan->Instance != CAN1)
    {
        return;
    }
	
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8] = {0};
		
		// 读取接收帧（带错误处理）
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
    {
        printf("CAN Receive Failed!\r\n");
        return;
    }

    // 校验：仅处理 M2006 反馈帧 + 8 字节数据
    if (RxHeader.StdId == M2006_FEEDBACK_ID && RxHeader.DLC == 8)
    {
        // 解析电机反馈数据
        int16_t motor_angle = (RxData[0] << 8) | RxData[1];
        int16_t motor_speed = (RxData[2] << 8) | RxData[3];
        int16_t motor_current = (RxData[4] << 8) | RxData[5];
			
			  // 换算为实际物理值
        float actual_angle = motor_angle * 0.087890625f;      // 实际角度（°）
        int16_t actual_speed = motor_speed;                    // 转速（rpm），无需换算
        //float actual_current_A = motor_current * 0.01f;        // 实际电流（A）
        int16_t actual_current_mA = motor_current * 10;        // 实际电流（mA）

        // 串口输出调试信息
        // 格式1：保留小数，显示国际单位
        //printf("M2006: Angle=%.2f°, Speed=%d rpm, Current=%.2f A\r\n", 
        //       actual_angle, actual_speed, actual_current_A);
        
        // 格式2：整数显示（mA）
        printf("M2006: Angle=%.2f°, Speed=%d rpm, Current=%d mA\r\n", 
                actual_angle, actual_speed, actual_current_mA);
    }
}