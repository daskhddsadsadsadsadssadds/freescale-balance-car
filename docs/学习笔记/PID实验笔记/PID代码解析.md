# 平衡车 PID 代码解析

阅读对象为当前工作区的 BalanceLab-RemoteMedian。先打开同目录的 [逐帧示例](双环逐帧解析.html)，切换“正在前倾”和“正在回正”。两次车身都向前偏了 3°，车轮却收到不同的指令。弄懂这个区别，就能读懂直立环。接下来去看是谁在决定要保持的角度。

## 1　从主程序找到真正计算 PID 的地方

|阅读位置|这一步要回答的问题|
|---|---|
|[main.c](../01-STM32完整工程/BalanceLab-RemoteMedian/Core/Src/main.c) 第 100、111 行|上电执行一次 app_init，循环调用 app_poll|
|[scheduler.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/App/scheduler.c) 与 [app.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/App/app.c) 第 477 行|TIM4 每毫秒计时。控制任务到期后由主循环运行，连续两个控制周期未完成更新会关 PWM|
|app.c 的 run_control，第 163 行附近|读 IMU，更新姿态。每五次控制任务读取一次编码器，再处理命令|
|[command.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/command.c) 第 137 行|control_command 决定继续、取消还是开始一次动作|
|[control.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/control.c) 第 109 行|control_step 先做模式和保护判断，再决定哪些控制环更新|
|[loops.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/loops.c) 第 17、28、40 行|速度、直立、转向各自怎样定义误差|
|[pid.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/pid.c) 第 17 行|积分如何保存，什么情况下暂停累加|
|app.c 第 430–449 行与 [motor.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Board/motor.c)|条件补偿、左右轮修正、方向引脚和 TIM1 比较值|

### 先看 app.c 里的三次调用

```c
control_command(&car, command, &pose);
output = control_step(&car, &pose, speed, speed_ready);
// 这里省略记录、保护和输出修正，下面会逐项说明
motor_apply(output);
```

- `&car` 取出控制器的地址。函数可以把这次的目标、积分和历史速度留到下次使用。若每 10 ms 都重新清空 car，积分就永远积不起来。
- `const Attitude *pose` 让函数通过指针读取姿态。写成 `pose->angle_deg` 等价于 `(*pose).angle_deg`。
- `WheelSpeed wheels` 按值传入，所以读成员用 `wheels.left_rps`。名字中的 rps 表示每秒几圈。
- `speed_ready` 表示本轮有新测速结果。每 10 ms 都算直立环，只有每第 5 次才会刷新外环。其余四次仍使用上次的目标角。周期是 0.01 秒和 0.05 秒。
- 命令的数值 0 表示本周期没有新命令，字符 `'0'` 表示取消运动。C 语言里两者不同。

## 2　角度与轮速从哪里来

[attitude.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/attitude.c) 按当前竖装方向计算俯仰角。前倾为正，陀螺仪以 Z 轴测俯仰。

```c
// 等价写法，角度单位为度
accel_deg = -atan2f(ay, ax) * 57.29578f - 4.0f;
rate_dps = (gz - bias_raw) / 131.0f;
predicted = last_angle + rate_dps * 0.01f;
angle_deg = predicted + 0.02f * correction;
```

静止标定会估算陀螺仪零偏。4° 是安装与平衡基准修正。正常修正量是重力估算角减预测角。低倾角、低角速度的前后行进阶段还会用中值和限幅，详见第 7 节。直立环读的是融合后的 angle_deg，D 项使用角速度，避免把目标角阶跃直接微分。

[wheel_speed.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/wheel_speed.c) 先对计数差处理 16 位回绕。以每圈 1560 个计数为例，50 ms 内左侧变化 −39、右侧 +39。左右编码器安装方向相反，左乘 −1，右乘 +1，两轮得到相同的 39 ÷ 1560 ÷ 0.05 = 0.5 转/秒。速度环取平均，转向环取左减右。

## 3　直立环怎样决定电机力度

[loops.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/loops.c) 的 angle_loop 核心只有三行。

```c
const float proportional = gains.v[A_KP] * (pose->angle_deg - target_deg);
const float damping = gains.v[A_KD] * pose->rate_dps;
return proportional + damping;
```

比例项看车身比目标多倾斜了多少。角速度项看车身正在往哪边转。当前符号约定下，如果车身前倾超过目标，正输出使轮子向前追。这个正负号要和实际电机方向、IMU 安装、编码器符号一起理解。

|目标角|实际角|角速度|P 项|D 项|两轮公共量|
|---:|---:|---:|---:|---:|---:|
|0°|3°|+20°/s|165‰|+50‰|215‰|
|0°|3°|−20°/s|165‰|−50‰|115‰|

这两行是固定输入下的控制函数输出。假设使用默认参数、此前没有别的积分、没有干扰补偿。车身正在回正时，轮子少追 100‰，即少给 10 个百分点的占空比。轮速不会直接按这个比例变化。

control.c 会先复制姿态，再单独处理 D 项使用的角速度。MODE_SPEED 下前后目标为 0、角速度绝对值低于 30°/s 时可执行一阶平滑。已有历史时采用本帧 85% 加上次滤波结果 15%。前后运动或角速度过大时直接使用当前原值。直立积分由 control_step 另外计算，默认 Ki=0，积分分量限于 ±50‰。

## 4　速度环如何让车减速

```c
const float average = (wheels.left_rps + wheels.right_rps) * 0.5f;
const float error = target_rps - average;
return pi_step(error, gains.v[S_KP], gains.v[S_KI], SPEED_DT,
               MAX_LEAN_DEG, integral);
```

速度环的输出单位是度。这个值存入 car->target_deg，再由直立环读取。以示例“向前漂移”第 50 ms 为例，初始积分为零，目标是原地平衡。

|变量|代入过程|结果|
|---|---|---:|
|速度误差|0 − 0.5|−0.5 转/秒|
|比例项|5.75 × (−0.5)|−2.875°|
|新积分项|0 + 3 × (−0.5) × 0.05|−0.075°|
|目标角|−2.875 − 0.075|−2.95°|
|直立环角度误差|0 − (−2.95)|+2.95°|
|公共指令|55 × 2.95 + 2.5 × 0|+162.25‰|
|混合取整后|左右轮相同|+162‰|

为什么要减速，轮子还收到正指令？直立环需要先让轮轴向前赶，车身相对轮轴形成后倾。实际车身开始后倾以后，角度和角速度反馈都会改变，控制器会重新计算。示例把输入固定住，展示不了后续减速曲线。

### 看懂积分限幅

```c
const float next = limit_symmetric(*integral + ki * error * dt_s, maximum);
const float candidate = kp * error + next;
if (fabsf(candidate) <= maximum || candidate * error < 0.0f)
{
    *integral = next;
}
```

`*integral` 保存已经乘过 Ki 的积分贡献，单位为度。next 先试算新值。如果总量越界、当前误差还会把它推得更远，就保留旧值。误差开始把输出往回拉时，允许积分回退。最后对 PI 输出再次限幅。这样可以减少长时间饱和后还继续往原方向用力的现象。

速度 Kd 默认为 0。打开后按上次速度减本次速度再除以 0.05，乘 Kd，微分贡献单独限到 ±2°。最终外环目标角限于 ±8°。在 W/S 中还有同向加深倾角的速率限制和积分回退。8° 限制的是目标，30° 才是融合角整车停机阈值。

## 5　收到 W 后为什么第一下可能向后

[console.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Board/console.c) 接收单独一行 W。app.c 判断模式、姿态和已有动作。control_command 记录点动方向。advance_tap 每 10 ms 更新一次，不需要连续发 W。起步按下式生成给定上限。

```c
const float smooth = scale * scale * (3.0f - 2.0f * scale);
car->target_rps = drive_reference(car, pose, sign, TAP_SPEED_RPS * smooth);
```

W/S 总时长 3000 ms，起步和减速各 1200 ms。最高 2 转/秒。drive_reference 还会结合实测速度、姿态和波动限制增长。2 转/秒是上限。点动时长包括斜坡，不能用 2 乘 3 推定实际转数。

下表固定姿态、角速度、反馈速度均为零，第一帧处理 W。从测速分频计数为零开始。实车的命令到达时间可能处于任意分频相位。

|时刻|给定转/秒|目标角|左右混合后|最终左 / 右|
|---:|---:|---:|---:|---:|
|10 ms|0.00041|0°|0‰|0 / 0‰|
|50 ms|0.01013|0.05975°|−3‰|−3 / −3‰|
|100 ms|0.03935|0.23370°|−12‰|−12 / −12‰|
|150 ms|0.08594|0.51445°|−28‰|−32 / −32‰|
|200 ms|0.14815|0.89439°|−49‰|−74 / −69‰|
|300 ms|0.30000|1.84617°|−101‰|−106 / −105‰|

第 50 ms 时，目标角比实际角大，55 × (0 − 0.05975) 约为 −3.29‰，向零截断得到 −3‰。这个方向有利于让车身向前倾。指令很小，车轮可能根本没有转。后续车身真向前倾时，P、D 和起步辅助可能使公共量变正，轮子才向前追。

## 6　左右轮为何不同

[loops.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/loops.c) 的 turn_loop 计算目标轮速差减实际轮速差。R 的目标为正，L 为负。转向环采用 30 / 2 的 PI，控制器还会根据误差叠加起转辅助，两者合计限于 ±100‰。

```c
const float half = 0.5f * diff_pwm;
// 以下省略类型转换
left  = limit_symmetric(common_pwm + half, PWM_LIMIT);
right = limit_symmetric(common_pwm - half, PWM_LIMIT);
```

右转示例第 100 ms，公共量 0，差分 +100‰，混合后左右分别 +50 和 −50‰。MODE_SPEED 的分轮死区补偿使它们变成 +72 和 −70‰。左右幅值不同来自标定曲线。满量程为 1000‰，软件单轮限制 650‰。

[deadzone.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/deadzone.c) 只在 20‰ 到 120‰ 之间增强低速指令，50‰ 处增强最多。随后按条件尝试同步与偏航修正。[wheel_sync.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/wheel_sync.c) 和 [yaw_hold.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Control/yaw_hold.c) 都要求速度和差速目标为零。它们不会直接干预正常的非零 W/S 给定。最后 motor_apply 用指令符号设置方向脚，绝对值写 TIM1 的 CH1 和 CH4。ARR=7199，215‰ 对应 CCR=1548。

## 7　排查“动一下又回正”时看哪里

工作区当前源码已更新行进判断。当前 attitude_update_motion 在 W/S 行进、预测倾角绝对值小于 6°、俯仰角速度绝对值小于 15°/s 时使用三帧中值。刚启用、样本不足三帧，或者条件不满足时，accel_med_deg 取原始角。低动态阶段还把融合修正差限制在 ±6°，每帧对预测角的修正最多 0.12°。

|检查点|读哪个量|结果|
|---|---|---|
|首次启动动作、L/R 持续判断|control_ready 使用融合角和原始重力角，角度各不超过 10°，角速度绝对值小于 20°/s|不满足时拒绝启动或提前结束转向|
|W/S 运动中|drive_allowed 用 accel_med_deg 判 18° 和 15° 相关条件，并检查融合角、角速度等|可能调用 end_tap 取消行进，保留速度积分|
|W/S 持续越界|transient_ms 仍通过 control_ready 检查原始角等量|连续 60 ms 不满足就退出|
|整车保护|must_stop 检查融合角绝对值 ≥30°、原始重力角绝对值 ≥60° 等|停止输出并退回 IDLE|
|日志|END 的 acc10 和 flags 仍体现原始角，ACCEL 判据用 accel_med_deg|一条原始尖峰无法单独证明触发了 ACCEL|

end_tap 会把速度目标和差速目标设为 0，但不会在该函数中将 target_deg 强制清零。下一次速度更新才按新的目标重新算目标角。因此结束行进后，平衡控制仍可能继续给电机输出。字符 X 会重置控制器并停止电机。不要把点击停止行进当成关闭电机。

## 8　怎样把源码与实车对应起来

- 默认参数在 [car_config.h](../01-STM32完整工程/BalanceLab-RemoteMedian/User/Config/car_config.h)，数组初值在 loops.c。启动时从有效 Flash 参数页加载。蓝牙 GET 才能确认车上当前值。曾经保存过的速度 Kp=8 与本例的编译默认值 5.75 需区分。
- [tune.c](../01-STM32完整工程/BalanceLab-RemoteMedian/User/App/tune.c) 中 SET 改 RAM，SAVE 需要停机并会启动重新标定，标定成功后可自动平衡。阅读代码无需发送写入或动作指令。
- 阅读已有 END、LAST 或 HIST 记录时，先看原因和时长，再看 ref100 与 v100。前者是目标速度乘 100，后者是平均实测速度乘 100。HIST 还包含目标角 lean100 和上一周期电机输出。读取后要核对方向及时间，防止把上一条记录当成新的。
- 练习时可以先用自己的话回答三道题。为什么 10 ms 需要读姿态、50 ms 才更新速度？为什么小车向前漂时会给出负目标角？为什么取消运动时电机仍可能转动？

