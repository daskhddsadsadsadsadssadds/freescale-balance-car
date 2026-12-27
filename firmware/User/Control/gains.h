/**
 * @file    gains.h
 * @brief   六项 PID 增益的集中存放，支持蓝牙在线调参与 Flash 持久化。
 *
 * 传统的写法是把 ANGLE_KP、SPEED_KI 等各自写死成 #define。这个工程为了
 * 能在手机上通过蓝牙（HC-05）在线改参数，把它们改成运行时可变的一维数组
 * `gains.v[]`，用枚举下标访问。
 *
 * 六项增益按「角度环 3 项 + 速度环 3 项」的顺序排成一个数组：
 *
 *   下标       名称        属于哪个环    作用
 *   A_KP      角度比例     直立内环      每偏 1° 输出的纠正力度
 *   A_KI      角度积分     直立内环      消除倾角稳态偏差（默认 0）
 *   A_KD      角度阻尼     直立内环      用角速度给振荡「踩刹车」（正号）
 *   S_KP      速度比例     速度外环      速度误差 → 目标倾角
 *   S_KI      速度积分     速度外环      消除前进/后退的稳态漂移
 *   S_KD      速度微分     速度外环      抑制速度突变（默认 0）
 *
 * 为什么要用数组而不是一堆独立变量？因为蓝牙命令 `SET ANGLE KP 55`、
 * `GET`、`SAVE` 都要「按编号」读写某一项，数组让这一套命令解析、Flash 存取
 * 可以写成统一的循环，不用为每个参数写一份重复代码。
 */
#ifndef BALANCE_GAINS_H
#define BALANCE_GAINS_H
#include <stdbool.h>
#include "control.h"

/* 增益数组下标。A = 角度（Angle），S = 速度（Speed），KP/KI/KD 是 PID 三项。 */
enum { A_KP, A_KI, A_KD, S_KP, S_KI, S_KD, GAIN_COUNT };

/* 六项增益的一维数组封装。GAIN_COUNT 固定为 6，用于循环遍历。 */
typedef struct { float v[GAIN_COUNT]; } Gains;

/* 编译默认值，DEFAULT 命令或 Flash 无有效记录时用它。 */
extern const Gains factory;

/* 当前生效的增益。被蓝牙 SET 直接改写，SAVE 后写入 Flash。 */
extern Gains gains;

/* 检查一组增益是否在硬件允许的安全范围内（不代表该组合能稳定）。 */
bool gains_valid(const Gains *p);

/* 用新增益覆盖当前值，并清理受影响的积分/微分记忆，避免切换参数时冲击。 */
void gains_apply(Controller *c, Gains next);

#endif
