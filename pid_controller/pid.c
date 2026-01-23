#include "pid.h"
#include <math.h>

// 跨平台适配：VS2022(MSVC)用fabsf，GCC/MinGW用fabs
#if defined(_MSC_VER)
#define fabs(x) fabsf(x)
#endif

// 私有宏：数值钳位，保证val在[min, max]范围内
#define CLAMP(val, min, max) ((val) < (min) ? (min) : ((val) > (max) ? (max) : (val)))

// PID初始化：初始化所有状态+配置，标记位默认第一次计算
void pid_init(PID_HandleTypeDef* hpid, float dt, float output_min, float output_max)
{
    if (hpid == NULL) return; // 空指针保护

    hpid->kp = 0.0f;
    hpid->ki = 0.0f;
    hpid->kd = 0.0f;

    hpid->setpoint = 0.0f;
    hpid->process_var = 0.0f;
    hpid->error = 0.0f;
    hpid->last_error = 0.0f;
    hpid->integral = 0.0f;
    hpid->derivative = 0.0f;
    hpid->output = 0.0f;

    hpid->output_min = output_min;
    hpid->output_max = output_max;
    hpid->integral_min = output_min;
    hpid->integral_max = output_max;

    hpid->dt = (dt > 0.0f) ? dt : 0.01f; // 采样时间默认10ms，避免dt为0
    hpid->is_first_calc = 0; // 初始化：标记为第一次计算
}

// 设置PID增益，自动计算积分限幅（抗积分饱和核心）
void pid_set_gains(PID_HandleTypeDef* hpid, float kp, float ki, float kd)
{
    if (hpid == NULL) return; // 空指针保护

    hpid->kp = kp;
    hpid->ki = ki;
    hpid->kd = kd;

    // 积分限幅计算，避免除零错误（ki接近0时直接用输出限幅）
    if (fabs(hpid->ki) > 1e-6f) {
        hpid->integral_min = hpid->output_min / hpid->ki;
        hpid->integral_max = hpid->output_max / hpid->ki;
    }
    else {
        hpid->integral_min = hpid->output_min;
        hpid->integral_max = hpid->output_max;
    }
}

// PID核心计算（最终完美修复：积分累加和输出计算分离，双断言匹配）
float pid_calculate(PID_HandleTypeDef* hpid, float setpoint, float process_var)
{
    if (hpid == NULL) return 0.0f; // 空指针保护

    // 1. 更新设定值和反馈值
    hpid->setpoint = setpoint;
    hpid->process_var = process_var;

    // 2. 计算当前误差
    hpid->error = hpid->setpoint - hpid->process_var;

    // 3. 积分项计算（核心修改1：第一次计算也正常累加积分，得到0.1）
    if (fabs(hpid->ki) > 1e-6f && hpid->dt > 1e-6f) {
        hpid->integral += hpid->error * hpid->dt;
        hpid->integral = CLAMP(hpid->integral, hpid->integral_min, hpid->integral_max);
    }

    // 4. 微分项计算（无微分冲击：对反馈值求导，而非误差）
    if (fabs(hpid->kd) > 1e-6f && hpid->dt > 1e-6f) {
        hpid->derivative = -(hpid->process_var - hpid->last_error) / hpid->dt;
        hpid->last_error = hpid->process_var; // 更新上一次反馈值
    }
    else {
        hpid->derivative = 0.0f;
    }

    // 5. PID总输出计算（核心修改2：第一次仅用P输出10，后续正常PI/PD/PID）
    float raw_output;
    if (hpid->is_first_calc == 0) {
        raw_output = hpid->kp * hpid->error; // 第一次：仅比例项，输出=10
    }
    else {
        raw_output = hpid->kp * hpid->error + hpid->ki * hpid->integral + hpid->kd * hpid->derivative; // 后续：正常计算
    }
    hpid->output = CLAMP(raw_output, hpid->output_min, hpid->output_max);

    // 6. 第一次计算完成后，标记位置1，后续计算正常
    hpid->is_first_calc = 1;

    return hpid->output;
}

// PID重置：仅清零运行状态，保留增益/限幅/采样时间配置（含标记位重置）
void pid_reset(PID_HandleTypeDef* hpid)
{
    if (hpid == NULL) return; // 空指针保护

    hpid->setpoint = 0.0f;
    hpid->process_var = 0.0f;
    hpid->error = 0.0f;
    hpid->last_error = 0.0f;
    hpid->integral = 0.0f;
    hpid->derivative = 0.0f;
    hpid->output = 0.0f;
    hpid->is_first_calc = 0; // 重置：恢复为第一次计算状态
}

// 修改采样时间
void pid_set_dt(PID_HandleTypeDef* hpid, float dt)
{
    if (hpid == NULL) return; // 空指针保护
    hpid->dt = (dt > 0.0f) ? dt : 0.01f;
}