/**
 * @file    car_config.h
 * @brief   飞思平衡车参数表。调试时先确定测量方向，再调整控制参数。
 *
 * 物理方向：车头方向为正，前倾为正，差速按左轮减右轮计算。
 * 注意：下列增益为实验起点。每次只改一个量，记录实测波形。
 *
 * ============================================================================
 * 【三环控制架构总览】
 *
 * 两轮平衡车采用经典的「串级三环」结构，由外到内依次是：
 *
 *   ① 转向环 (turn_loop)   输入：左右轮速之差    输出：两轮 PWM 之差 (diff_pwm)
 *   ② 速度环 (speed_loop)  输入：左右平均轮速    输出：目标倾角   (target_deg)
 *   ③ 直立环 (angle_loop)  输入：车身倾角+角速度 输出：两轮公共 PWM (common)
 *
 *   最终 PWM 分配：mix_wheels(common, diff_pwm)
 *      左轮 = common + diff/2
 *      右轮 = common - diff/2
 *
 * 数据流向（每个 50ms 外环周期内）：
 *   IMU 姿态 → [直立环 10ms] → 公共 PWM
 *   编码器轮速 → [速度环 50ms] → 目标倾角 → 喂给直立环
 *   编码器轮速 → [转向环 50ms] → 差速 PWM → 与公共 PWM 混合
 *
 * 为什么用串级：直立环直接对倾角闭环，响应最快（10ms），负责「站得住」；
 * 速度环在外层把平均速度锁到目标值，负责「停得住、不漂移」；转向环处理
 * 左右差速，负责「转向」。三层各司其职，避免单环耦合。
 *
 * ============================================================================
 * 【调参指南】（按顺序，一次只改一个量）
 *
 * 1. 先直立环：ANGLE_KP 从小到大，直到车能「勉强立住但来回摆」，再加
 *    ANGLE_KD 阻尼压住摆动。
 *    经验结论（实车验证）：阻尼必须用「正号」+Kd*rate，负号会导致左右大幅震荡。
 * 2. 再速度环：SPEED_KP/SPEED_KI 抑制「持续前进漂移」，让车停在原地。
 * 3. 最后转向环：TURN_KP/TURN_KI 控制原地/行进转向。
 *
 * 平衡零点：PITCH_TRIM_DEG 是姿态角 0 点的粗基准。
 *    调小 → 平衡点前移（纠正「总向前倾」）；调大 → 平衡点后移（纠正「总向后倒」）。
 *
 * 横滚方向：ROLL_DAMP_GAIN 保持 0（关闭）。两轮车横滚天然不稳定，
 *    加横滚阻尼反而引起左右大幅摆动，根因在机械轮距/质心，软件救不了。
 *
 * ============================================================================
 */
#ifndef BALANCE_CAR_CONFIG_H
#define BALANCE_CAR_CONFIG_H

/* 01 · 计时单位 ----------------------------------------------------------- */
/* TIM4 的 1 ms 节拍由 CubeMX 配置。调度用毫秒，积分和测速公式用秒。 */
#define CONTROL_MS           10U     /* 每 10 个节拍更新一次姿态和直立环 */
#define SPEED_DIVIDER        5U      /* 每 5 次直立计算，更新一次轮速和外环 */
#define CONTROL_DT           (CONTROL_MS * 0.001f)
#define SPEED_DT             (SPEED_DIVIDER * CONTROL_DT)
#define REPORT_MS            100U    /* 向电脑发送状态的间隔，不影响采样频率 */

/* 02 · 编码器与电机方向 --------------------------------------------------- */
#define COUNTS_PER_REV       1560.0f /* 13 线 × 4 倍频 × 30 减速比，按轮端一圈计 */
#define LEFT_ENCODER_SIGN    (-1)    /* 左右镜像安装。手推向前时，左右轮速应同为正 */
#define RIGHT_ENCODER_SIGN   1
#define LEFT_MOTOR_SIGN      1       /* 仅修正电机方向，不会改变编码器读数 */
#define RIGHT_MOTOR_SIGN     1

/* 03 · 竖装 IMU，X 轴朝上，俯仰绕 Z 轴 ---------------------------------- */
#define CALIBRATION_SAMPLES  150U    /* 上电时保持车身竖直静止，采样求陀螺仪零偏 */
#define CALIBRATION_GAP_MS   8U      /* 仅在启动阶段使用，运行时不做阻塞延时 */
#define PITCH_GYRO_SIGN      (+1.0f) /* 缓慢前倾时，角速度应与俯仰角的变化同号 */
#define PITCH_TRIM_DEG       4.0f    /* 原始角粗基准，调小前移平衡点，纠正前倾 */
#define ACCEL_WEIGHT         0.02f   /* 每次用重力角修正预测误差的 2% */

/* 04 · 直立环 PD，输入角度与角速度，输出两轮公共 PWM（千分比） ------------ */
#define ANGLE_KP             55.0f   /* 每偏离 1°，比例项修正 55‰（抗大力推，配合上限放宽） */
#define ANGLE_KD             2.5f    /* 每变化 1°/s，微分项修正 2.5‰（正号阻尼） */

/* 05 · 速度环 PI，输入平均轮速误差，输出目标倾角 ------------------------- */
#define SPEED_KP             6.0f    /* 速度误差 1 转/秒，对应 6° 的比例修正（抑制前进漂移） */
#define SPEED_KI             4.0f    /* 积分快速消除稳态偏置（往后倒说明标定零点与真实平衡点有残余误差） */
#define MAX_LEAN_DEG         8.0f    /* 限制外环给出的目标角，不是倒地阈值 */

/* 06 · 转向环 PI，输入差速误差，输出两轮 PWM 之差 ------------------------ */
#define TURN_KP              30.0f
#define TURN_KI              2.0f
#define MAX_DIFFERENCE       100.0f  /* 差分上限 100‰，混合时左右各分配一半 */
#define COMMAND_RPS          0.4f    /* 串口 W/S 的目标轮速或 L/R 的目标差速 */
#define ROLL_DAMP_GAIN       0.0f    /* 能立住的那一版没有横滚阻尼，设为 0 还原 */

/* 07 · 启停条件和输出限制 ------------------------------------------------- */
#define PWM_LIMIT            650     /* 单轮最大指令 ±650‰，即占空比上限 65%（为抗大力推继续放宽） */
#define START_ANGLE_DEG      10.0f   /* 启动时融合角和重力角落在此范围内（放宽，不需精确竖直） */
#define START_RATE_DPS       20.0f   /* 启动前确认车身没有快速转动（放宽） */
#define STOP_ANGLE_DEG       30.0f   /* 融合角达到此值时停机 */
#define STOP_ACCEL_DEG       60.0f   /* 重力角单独检查，避免等待滤波结果追上 */
#define LINK_TIMEOUT_MS      1200U   /* 运行时收不到有效续期命令就停机 */

/* 08 · 空载对比实验的低速补偿（单位均为千分比） --------------------------- */
#define DZ_START             20      /* 不放大零点附近的小幅扰动 */
#define DZ_PEAK              50      /* 原始指令为 5% 时，增加量最大 */
#define DZ_BOOST             20      /* 最多增加 2 个百分点 */
#define DZ_END               120     /* 到 12% 时退出补偿，恢复原指令 */

/* 09 · 独立补偿实验。四个参数是峰值增量，不是最终的电机指令。 */
#define DZ_L_FWD             22      /* +50 → +72‰ */
#define DZ_L_REV             25      /* −50 → −75‰ */
#define DZ_R_FWD             20      /* +50 → +70‰ */
#define DZ_R_REV             20      /* −50 → −70‰ */

#if PWM_LIMIT < 1 || PWM_LIMIT > 1000
#error "PWM_LIMIT must be in [1,1000]"
#endif
#if CONTROL_MS == 0 || SPEED_DIVIDER == 0 || CALIBRATION_SAMPLES == 0
#error "Sampling periods and calibration count must be positive"
#endif

#endif /* BALANCE_CAR_CONFIG_H */
