#ifndef __CAN_M2006_H__  // 头文件保护宏（防止重复包含）
#define __CAN_M2006_H__

// 引入必要的底层头文件（供声明使用）
#include "stm32f4xx_hal.h"
#include <stdio.h>

// -------------------------- 对外暴露的宏定义 --------------------------
// M2006 电机核心参数（其他文件需要时可直接引用）
#define M2006_CURRENT_MIN (-10000)  // 最小控制电流
#define M2006_CURRENT_MAX (10000)  // 最大控制电流
#define M2006_CTRL_ID     0x200    // 控制帧标准ID
#define M2006_FEEDBACK_ID 0x201    // 反馈帧标准ID

// -------------------------- 对外暴露的函数声明 --------------------------
/**
 * @brief 发送 M2006 电机控制指令（带电流范围限制+错误处理）
 * @param motor1_current 电机控制电流（范围：-10000 ~ 10000，超出会自动截断）
 * @retval 无
 */
void M2006_Send_Cmd(int16_t motor1_current);

/**
 * @brief CAN RX FIFO0 中断回调函数（已做 CAN1 校验+数据合法性校验）
 * @param hcan CAN 外设句柄
 * @retval 无
 * @note 该函数是 HAL 库回调函数，无需手动调用，由中断触发
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

/**
 * @brief 串口重定向函数（供 printf 使用，输出到 USART1）
 * @param ch 要发送的字符
 * @param f 文件句柄（兼容标准库，无实际意义）
 * @return 发送成功的字符
 */
int fputc(int ch, FILE *f);

#endif /* __CAN_M2006_H__ */