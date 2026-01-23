#define  _CRT_SECURE_NO_WARNINGS
#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stdbool.h>

// PID控制块结构体，封装所有内部状态和参数
typedef struct {
    // PID增益参数
    float kp;   // 比例系数
    float ki;   // 积分系数
    float kd;   // 微分系数

    // 内部状态变量
    float setpoint;       // 设定值（目标值）
    float process_var;    // 过程变量（反馈值）
    float error;          // 当前误差 = setpoint - process_var
    float last_error;     // 上一次误差（用于反馈值求导）
    float integral;       // 积分项累计值
    float derivative;     // 微分项计算值
    float output;         // PID输出值

    // 边界限制参数
    float output_min;     // 输出最小值（限幅）
    float output_max;     // 输出最大值（限幅）
    float integral_min;   // 积分最小值（anti-windup）
    float integral_max;   // 积分最大值（anti-windup）

    // 时间相关（外部传入，无系统依赖）
    float dt;             // 采样时间（s）
    uint8_t is_first_calc;// 关键新增：是否第一次计算（0=是，1=否），用于延迟积分
} PID_HandleTypeDef;

/**
 * @brief  PID初始化函数
 * @param  hpid: PID控制块指针
 * @param  dt: 初始采样时间（s）
 * @param  output_min: 输出最小值
 * @param  output_max: 输出最大值
 * @retval 无
 */
void pid_init(PID_HandleTypeDef* hpid, float dt, float output_min, float output_max);

/**
 * @brief  设置PID增益参数
 * @param  hpid: PID控制块指针
 * @param  kp: 比例系数
 * @param  ki: 积分系数
 * @param  kd: 微分系数
 * @retval 无
 */
void pid_set_gains(PID_HandleTypeDef* hpid, float kp, float ki, float kd);

/**
 * @brief  PID计算核心函数（无微分冲击版）
 * @param  hpid: PID控制块指针
 * @param  setpoint: 本次设定值
 * @param  process_var: 本次过程反馈值
 * @retval PID输出值（已限幅）
 */
float pid_calculate(PID_HandleTypeDef* hpid, float setpoint, float process_var);

/**
 * @brief  PID状态重置函数
 * @param  hpid: PID控制块指针
 * @retval 无
 */
void pid_reset(PID_HandleTypeDef* hpid);

/**
 * @brief  修改PID采样时间（扩展API）
 * @param  hpid: PID控制块指针
 * @param  dt: 新的采样时间（s）
 * @retval 无
 */
void pid_set_dt(PID_HandleTypeDef* hpid, float dt);

#endif // PID_H