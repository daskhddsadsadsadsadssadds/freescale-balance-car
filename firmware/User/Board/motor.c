/**
 * @file    motor.c
 * @brief   TB6612 电机驱动，负责方向、电机占空比和故障关断。
 *
 * TIM1 两个通道共用计数周期。左 CH1，右 CH4。驱动层不计算反馈速度。
 */
#include "motor.h"
#include "car_config.h"
#include "tim.h"

/* 01 · 启动 PWM，初始两路都为 0 ----------------------------------------- */
bool motor_start(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0U);
    return HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) == HAL_OK &&
           HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) == HAL_OK;
}

/* 02 · 单轮输出 --------------------------------------------------------- */
/* 正值时 IN1 高、IN2 低，负值时反过来。零指令时两个方向引脚都拉低。
 * 方向脚与 PWM 的作用分开：正负号决定方向，绝对值决定占空比。 */
static void drive(GPIO_TypeDef *port, uint16_t in1, uint16_t in2,
                  uint32_t channel, int32_t command)
{
    const uint32_t magnitude = (uint32_t)(command < 0 ? -command : command);
    const uint32_t duty = magnitude > PWM_LIMIT ? PWM_LIMIT : magnitude;
    /* ARR 为 7199 时，一个 PWM 周期有 7200 个计数，300‰ 对应 CCR=2160。 */
    const uint32_t ticks = (__HAL_TIM_GET_AUTORELOAD(&htim1) + 1U) * duty / 1000U;
    HAL_GPIO_WritePin(port, in1, command > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(port, in2, command < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, channel, ticks);
}

/* 03 · 左右轮方向独立修正，保持控制层的正向定义一致 ---------------------- */
void motor_apply(MotorOutput output)
{
    drive(LEFT_IN1_GPIO_Port, LEFT_IN1_Pin, LEFT_IN2_Pin, TIM_CHANNEL_1,
          output.left * LEFT_MOTOR_SIGN);
    drive(RIGHT_IN1_GPIO_Port, RIGHT_IN1_Pin, RIGHT_IN2_Pin, TIM_CHANNEL_4,
          output.right * RIGHT_MOTOR_SIGN);
}

/* 04 · 故障锁定。关闭的是 PWM 主输出，电池与驱动芯片仍然有电。 */
void motor_disable_pwm(void)
{
    /* 先清 MOE，再归零方向与比较寄存器。可从 TIM4 超时回调调用。 */
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    motor_apply((MotorOutput){0});
}
