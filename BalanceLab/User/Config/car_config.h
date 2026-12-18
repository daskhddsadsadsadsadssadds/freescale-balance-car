/**
 * @file    car_config.h
 * @brief   飞思平衡车参数表。调试时先确定测量方向，再调整控制参数。
 *
 * 物理方向：车头方向为正，前倾为正，差速按左轮减右轮计算。
 * 注意：下列增益为实验起点。每次只改一个量，记录实测波形。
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
#define ANGLE_SOFT_KP        44.0f   /* 小角度区的较低增益，平衡点附近更柔和不抖 */
#define ANGLE_SOFT_DEG       3.0f    /* 角度误差在此范围内用较低增益，超过后过渡回 ANGLE_KP */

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
