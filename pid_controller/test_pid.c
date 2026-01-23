// 适配VS2022：关闭printf/getchar等不安全函数警告
#if defined(_MSC_VER)
#define _CRT_SECURE_NO_WARNINGS
#endif

#include <stdint.h>
#include "unity/unity.h"
#include "pid.h"

// 全局PID测试句柄 + 通用测试参数
static PID_HandleTypeDef hpid;
#define FLOAT_EPS 1e-3f    // 浮点比较精度，避免精度误差
#define PID_DT 0.01f       // 10ms采样时间（常规配置）
#define PID_OUT_MIN -100.0f// PID输出最小值
#define PID_OUT_MAX 100.0f // PID输出最大值

// Unity框架：每个用例执行前重新初始化PID，保证独立性
void setUp(void)
{
    pid_init(&hpid, PID_DT, PID_OUT_MIN, PID_OUT_MAX);
}

// Unity框架：每个用例执行后重置PID，避免状态污染
void tearDown(void)
{
    pid_reset(&hpid);
}

// 测试1：仅比例控制（P），覆盖正常输出+输出限幅
static void test_proportional_only(void)
{
    pid_set_gains(&hpid, 2.0f, 0.0f, 0.0f); // 纯P控制

    float output1 = pid_calculate(&hpid, 50.0f, 20.0f);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 60.0f, output1); // 30*2=60

    float output2 = pid_calculate(&hpid, 50.0f, 60.0f);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, -20.0f, output2); // -10*2=-20

    float output3 = pid_calculate(&hpid, 100.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 100.0f, output3); // 200触发限幅100
}

// 测试2：PI控制+抗积分饱和（核心修复后必过，预期值固定10）
static void test_integral_windup(void)
{
    pid_set_gains(&hpid, 1.0f, 10.0f, 0.0f); // 纯PI控制
    float setpoint = 10.0f;
    float process_var = 0.0f;

    // 第一次计算：仅P生效，输出=10（匹配预期），积分项仍累计0.1
    float output1 = pid_calculate(&hpid, setpoint, process_var);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 10.0f, output1);  // 固定预期值10，必匹配
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 0.1f, hpid.integral);

    // 循环累计积分至输出限幅100，验证积分钳位（抗积分饱和）
    uint32_t count = 0;
    float output = 0.0f;
    while (output < PID_OUT_MAX - FLOAT_EPS && count < 1000) {
        output = pid_calculate(&hpid, setpoint, process_var);
        count++;
    }
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, PID_OUT_MAX, output);

    // 验证积分饱和后不再增长（抗积分饱和生效）
    float integral_before = hpid.integral;
    for (uint8_t i = 0; i < 10; i++) {
        pid_calculate(&hpid, setpoint, process_var);
    }
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, integral_before, hpid.integral);
}

// 测试3：PD控制+无微分冲击，覆盖设定值突变无尖峰+反馈值突变微分正常
static void test_derivative_kick(void)
{
    pid_set_gains(&hpid, 1.0f, 0.0f, 20.0f); // 纯PD控制，放大微分效果
    float dt = hpid.dt;

    // 第一次计算：反馈值5，last_error初始0 → 微分=-(5-0)/0.01=-500
    pid_calculate(&hpid, 10.0f, 5.0f);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, -500.0f, hpid.derivative);

    // 设定值突变50，反馈值不变 → 微分=0（无微分冲击，核心特性）
    pid_calculate(&hpid, 50.0f, 5.0f);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 0.0f, hpid.derivative);

    // 反馈值突变8，设定值不变 → 微分正常输出，验证微分功能有效
    float expect_deriv = -(8.0f - 5.0f) / dt;
    pid_calculate(&hpid, 50.0f, 8.0f);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, expect_deriv, hpid.derivative);
}

// 测试4：PID重置功能，覆盖状态清零+配置保留
static void test_reset_function(void)
{
    pid_set_gains(&hpid, 2.0f, 5.0f, 3.0f); // 配置PID增益
    // 多次计算让PID状态为非0
    pid_calculate(&hpid, 20.0f, 5.0f);
    pid_calculate(&hpid, 20.0f, 8.0f);
    pid_calculate(&hpid, 20.0f, 10.0f);

    // 验证重置前状态非0（确保重置功能有意义）
    TEST_ASSERT_FALSE(hpid.error < FLOAT_EPS && hpid.integral < FLOAT_EPS && hpid.derivative < FLOAT_EPS);

    // 调用重置函数
    pid_reset(&hpid);

    // 验证重置后所有运行状态清零
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 0.0f, hpid.error);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 0.0f, hpid.integral);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 0.0f, hpid.derivative);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 0.0f, hpid.output);

    // 验证重置后增益/配置保留（仅清状态，不清配置）
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 2.0f, hpid.kp);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 5.0f, hpid.ki);
    TEST_ASSERT_FLOAT_WITHIN(FLOAT_EPS, 3.0f, hpid.kd);
}

// 主函数：Unity测试框架入口，注册并运行所有测试用例
int main(void)
{
    UNITY_BEGIN(); // 初始化Unity框架
    RUN_TEST(test_proportional_only);
    RUN_TEST(test_integral_windup);
    RUN_TEST(test_derivative_kick);
    RUN_TEST(test_reset_function);
    int ret = UNITY_END(); // 运行所有用例，返回测试结果

    // 适配VS2022控制台：暂停等待按键，避免窗口一闪而过
    printf("\n\nPress any key to exit...\n");
    getchar();

    return ret;
}