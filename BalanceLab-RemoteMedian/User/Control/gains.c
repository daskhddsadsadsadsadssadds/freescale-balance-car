/**
 * @file    gains.c
 * @brief   增益的合法性校验与切换应用。
 *
 * 蓝牙调参时，用户可能输入一个离谱的值（比如 KP 填成 999，或负数）。
 * gains_valid 就是第一道「防火墙」：超出安全范围的参数直接被拒，不让它
 * 进入控制环，避免车瞬间失控。这个范围是调试时测出来的，不代表范围内
 * 的任意组合都能稳定站立——那需要实车逐项验证。
 */
#include "gains.h"
#include <math.h>

/* 调试输入边界，不代表边界内的任意组合都能稳定。
 * low/high 两个数组按 gains.h 里的下标顺序，与 v[] 一一对应：
 *   A_KP 20..90   A_KI 0..20   A_KD 0..8
 *   S_KP 0..12    S_KI 0..10   S_KD 0..1 */
bool gains_valid(const Gains *p)
{
    static const float low[] = {20,0,0,0,0,0};
    static const float high[] = {90,20,8,12,10,1};
    for (unsigned i=0; i<GAIN_COUNT; ++i)
    {
        if (!isfinite(p->v[i]) || p->v[i]<low[i] || p->v[i]>high[i]) { return false; }
    }
    return true;
}

void gains_apply(Controller *c, Gains next)
{
    /* 只重置被修改的积分或微分记忆，另一环保留。
     *
     * 为什么改参数要清积分？积分项是对历史误差的长期累积。如果 KP/KI 变了
     * 但积分还带着旧参数攒下的值，车会「记得」改参数前的修正量，切换瞬间
     * 猛地甩一下。所以：
     *   - 角度 KI 变了 → 清直立环积分 angle_i
     *   - 速度 KI 变了 → 清速度环积分 speed_integral
     *   - 速度 KD 变了 → 清微分记忆（speed_valid 置假，下次重算）
     * 没变的环的积分保留，避免把已经收敛好的平衡状态也一起抹掉。 */
    if (next.v[A_KI] != gains.v[A_KI]) { c->angle_i = 0; }
    if (next.v[S_KI] != gains.v[S_KI]) { c->speed_integral = 0; }
    if (next.v[S_KD] != gains.v[S_KD]) { c->speed_valid = false; }
    gains = next;
}
