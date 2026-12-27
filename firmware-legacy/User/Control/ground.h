/** 仅限防倒架内的落地短测。由 sweep_update 统一处理取消、通信和数据有效性。 */
#ifndef BALANCE_GROUND_H
#define BALANCE_GROUND_H

#include "sweep.h"

/* 默认沿用回退版本的落地时序。首帧接管实验仅在显式编译选项下启用。 */
#if defined(GROUND_KD1) && !defined(GROUND_DZ)
#error "Ground Kd comparison requires the compensated ground profile"
#endif
#ifdef GROUND_FAST_ENTRY
#define GROUND_PD_KEY 0x47504432U
#define GROUND_WAIT_MS 0U
#else
#ifdef GROUND_FEEDBACK
#define GROUND_PD_KEY 0x47504435U
#elif defined(GROUND_KD1)
#define GROUND_PD_KEY 0x47504434U /* 阻尼对比版单独启动，避免混用基准指令 */
#elif defined(GROUND_DZ)
#define GROUND_PD_KEY 0x47504433U /* 独立请求，旧版脚本无法误启动补偿实验 */
#else
#define GROUND_PD_KEY 0x47504431U
#endif
#define GROUND_WAIT_MS 1000U
#endif
#define GROUND_LINK_MS  500U
#define GROUND_FIRST_MS  50U   /* 只等下一帧轮速，不要求长时间站立 */
#define GROUND_RUN_MS  1000U
#define GROUND_PWM       80

#ifdef GROUND_DZ
#if defined(GROUND_FAST_ENTRY) || !defined(GROUND_KP25)
#error "Ground compensation requires delayed entry and Kp=25"
#endif
int16_t ground_compensate(int16_t pwm);
#endif

#ifdef GROUND_FEEDBACK
#ifndef GROUND_KD1
#error "Wheel feedback requires the Kd=1 ground test"
#endif
MotorOutput ground_feedback(const Sweep *s, MotorOutput base, WheelSpeed speed);
#endif

SweepResult ground_check(Sweep *s, const Attitude *pose, WheelSpeed v,
                         bool fresh, uint32_t now);

/* 冲击识别：判断当前重力角越界是否更像碰撞冲击（而非真实倒伏）。
 * 供 ground_check 与 sweep_update 共用的保护过滤。 */
bool ground_is_shock(const Attitude *pose);

#endif
