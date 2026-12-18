# 2026-12-18 开发日志 · 两轮自平衡车落地平衡调优

## 一、今日成果概述

从「交接的工程骨架」推进到**小车落地自主平衡成功**，并完成抗扰能力调优。核心里程碑：

1. 上电自动平衡（无需串口心跳、无需手动按键）
2. 关键 bug 修复（阻尼符号、死区补偿、横滚阻尼）
3. 平衡点前后对称校准
4. 抗倒能力调优（PWM 上限放宽）
5. 抗抖动调优（小角度降增益）

## 二、最终固件状态（当前已烧录版本）

### 关键参数（User/Config/car_config.h）

| 参数 | 值 | 说明 |
|------|-----|------|
| ANGLE_KP | 55.0 | 直立环比例（大角度抗倒） |
| ANGLE_SOFT_KP | 44.0 | 小角度低增益（压抖动） |
| ANGLE_SOFT_DEG | 3.0 | 小角度阈值，超此后平滑过渡回 KP |
| ANGLE_KD | 2.5 | 直立环微分（**正号阻尼**） |
| SPEED_KP | 6.0 | 速度环比例 |
| SPEED_KI | 4.0 | 速度环积分 |
| MAX_LEAN_DEG | 8.0 | 外环目标角上限 |
| PITCH_TRIM_DEG | 4.0 | 原始角基准（平衡点前移） |
| ROLL_DAMP_GAIN | 0.0 | 横滚阻尼（关闭） |
| PWM_LIMIT | 650 | 单轮 PWM 上限（65%，抗倒） |
| START_ANGLE_DEG | 10.0 | 启动角度容差 |
| STOP_ANGLE_DEG | 30.0 | 停机角度阈值 |

### 关键代码逻辑

1. **上电自动平衡**：`app_init` 设 `mode = MODE_SPEED`，`auto_balance = true`；倾倒退回 IDLE 后扶正自动恢复。
2. **阻尼正号**：`loops.c` 中 `damping = +ANGLE_KD * rate_dps`（实车验证正号能立住，负号会左右大幅震荡）。
3. **小角度降增益**：`angle_loop` 中，`|误差| ≤ 3°` 用低增益 44 压抖动，3°~6° 平滑过渡，>6° 用 55 抗倒。
4. **死区补偿**：`MODE_ANGLE || MODE_SPEED` 均调用 `deadzone_wheels()`。
5. **倾倒保护可恢复**：角度超 ±30° 退回 IDLE（非锁死），扶正到 ±10° 自动恢复。

## 三、今日调参关键结论（重要经验）

1. **阻尼符号是正号 `+Kd*rate`**，不是负号。早期「angle 和 rate 同号 → 正号是正反馈 → 应改负号」的推理是错误的，实车结果是正号才稳定。

2. **横滚阻尼（ROLL_DAMP_GAIN）应保持 0**。后期加入横滚阻尼后，车反而「左右大幅晃、不能平衡」。

3. **PITCH_TRIM_DEG 调小 = 平衡点前移**。「总向前倾」→ 调小 trim；「总向后倒」→ 调大 trim。

4. **KP 与「抖动/抗倒」的矛盾**：KP 大 → 抗倒强但抖动大；KP 小 → 稳但抗倒差。解决方案是「小角度降增益」——小角度低增益稳住，大角度高增益抗倒，平滑过渡。

5. **PWM 上限对抗倒的关键作用**：PWM_LIMIT=300（30%）时车偏 6.7° 输出就顶满，抗不住大力推；放宽到 650（65%）后抗倒能力大幅提升。

## 四、改动文件清单

| 文件 | 改动 |
|------|------|
| User/Config/car_config.h | 参数调优（KP、KD、TRIM、PWM、小角度降增益新增项） |
| User/Control/loops.c | 阻尼正号修正、小角度降增益实现 |
| User/Control/control.c | 倾倒保护可恢复、横滚阻尼接入 |
| User/Control/attitude.c | 横滚零偏标定（roll_bias） |
| User/Board/imu.c | 读取横滚轴 gy |
| User/App/app.c | 上电自动平衡、死区补偿覆盖 MODE_SPEED |
| User/Control/command.c | 运动命令逻辑（蓝牙遥控相关，已回退） |
| Core/Src/usart.c | 波特率（蓝牙调试用，已回退 115200） |
| Tools/baseline_best_20261218.md | 基准版本档案 |

## 五、待办 / 未完成

- 蓝牙遥控：已实现并验证代码逻辑（USART3 + W/S/L/R 命令），但 HC-05 与笔记本 COM 口连接存在「传出/传入」占用问题，暂回退；后续用安卓手机或换 BLE 模块可重新接入。
- 进一步抗扰：可继续微调 SOFT_DEG / SOFT_KP 阈值优化平衡手感。

## 六、编译 / 烧录命令

```bash
# 编译
cmake --build build/GroundFeedback

# 烧录（SWD，需 ST-Link 线插牢）
/d/bin/STM32_Programmer_CLI.exe -c port=SWD sn=37FF71064E573436638D1443 mode=NORMAL freq=1000 -d build/GroundFeedback/BalanceLab.bin 0x08000000 -v -rst
```
