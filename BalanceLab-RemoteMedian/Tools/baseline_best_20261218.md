# 平衡车「满意版本」基准档案

> 记录时间：2026-12-18 20:51
> 定位：用户确认「差不多可以了」的版本 —— 能平衡、前后抗推较对称、轻推稳、用力推也能保持。

## 一、实测效果

- 轻推：稳定平衡，来回幅度小。
- 用力推：能撑住、自己拉回（抗推能力达标）。
- 前后抗推：已调对称（前侧/后侧抗推能力接近）。
- 静止姿态：接近竖直，不再明显前倾/后倾。

## 二、当前关键参数（User/Config/car_config.h）

| 参数 | 值 | 说明 |
|------|-----|------|
| ANGLE_KP | 55.0f | 直立环比例（抗大力推，配合上限放宽） |
| ANGLE_KD | 2.5f | 直立环微分，**正号阻尼**（+Kd*rate） |
| SPEED_KP | 6.0f | 速度环比例 |
| SPEED_KI | 4.0f | 速度环积分 |
| MAX_LEAN_DEG | 8.0f | 外环目标角上限 |
| PITCH_TRIM_DEG | 4.0f | 原始角基准（调小前移平衡点） |
| PITCH_GYRO_SIGN | +1.0f | 俯仰角速度符号 |
| ACCEL_WEIGHT | 0.02f | 重力角融合系数 |
| ROLL_DAMP_GAIN | 0.0f | 横滚阻尼（关闭） |
| TURN_KP | 30.0f | 转向环比例 |
| TURN_KI | 2.0f | 转向环积分 |
| MAX_DIFFERENCE | 100.0f | 差分上限 |
| PWM_LIMIT | 650 | 单轮 PWM 上限（65% 占空比，抗大力推） |
| START_ANGLE_DEG | 10.0f | 启动角度容差 |
| START_RATE_DPS | 20.0f | 启动角速度容差 |
| STOP_ANGLE_DEG | 30.0f | 停机角度阈值 |
| CALIBRATION_SAMPLES | 150 | 标定采样数 |

## 三、三个关键结论（必须牢记，避免重蹈覆辙）

1. **阻尼符号是正号 `+ANGLE_KD * rate_dps`**，不是负号。
   - 实车验证：正号在 Kp=45 时能稳定平衡，改成负号后出现左右大幅震荡。
   - 之前「angle 和 rate 同号 → 正号是正反馈 → 应改负号」的推理是**错的**，实车结果是正号才对。

2. **横滚阻尼（ROLL_DAMP_GAIN）应保持 0**，不要加。
   - 横滚阻尼是后期加的，加了之后车反而「左右大幅晃、不能平衡」，是它把车搞坏的。

3. **PITCH_TRIM_DEG 调小 = 平衡点前移**，调大 = 平衡点后移。
   - 前后抗推不对称时，调这个值纠正，方向要实测判断（「总向前倾」→ 调小；「总向后倒」→ 调大）。

## 四、代码状态（关键逻辑）

1. 上电自动平衡：`app_init` 设 `mode = MODE_SPEED`，`auto_balance = true`。
2. 倾倒保护可恢复：`must_stop` 退回 `MODE_IDLE`（不锁死），扶正后自动恢复。
3. 死区补偿：`app.c` 中 `MODE_ANGLE || MODE_SPEED` 都调用 `deadzone_wheels()`。
4. 阻尼：`loops.c` 中 `damping = ANGLE_KD * rate_dps`（正号）。
5. 倒地恢复：角度超 ±30° 停机 → 扶正到 ±10° 且角速度 <20°/s 自动恢复。

## 五、编译 / 烧录命令

- 编译：`cmake --build build/GroundFeedback`
- 烧录：`/d/bin/STM32_Programmer_CLI.exe -c port=SWD sn=37FF71064E573436638D1443 mode=NORMAL freq=1000 -d build/GroundFeedback/BalanceLab.bin 0x08000000 -v -rst`
