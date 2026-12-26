# BalanceLab-RemoteMedian · 两轮自平衡车

> 基于 STM32 的两轮自平衡小车，最终提交版本。
> 主控 STM32F103C8T6 · MPU6050 姿态解算 · 编码器测速 · TB6612 驱动 · 蓝牙/串口遥控

## 项目功能

- 两轮自主直立平衡：直立环（角度 PD）+ 速度环（速度 PI）串级控制
- 蓝牙/串口遥控：前进、后退、转向、原地调速
- PID 参数在线调节：串口改参数，Flash 双页存储 + CRC 校验，掉电不丢失
- 姿态解算：陀螺仪积分 + 加速度计互补滤波，含三帧中值滤波抑制加速度平移尖峰
- 倾倒保护：融合角 ≥ 30° 或原始重力角 ≥ 60° 自动停止电机输出
- 电机死区补偿：低速区 smoothstep 平滑补强，抑制起转迟滞

## 硬件配置

| 模块 | 型号 / 方案 | 说明 |
|---|---|---|
| 主控 | STM32F103C8T6 | 核心板 |
| IMU | MPU6050 | I²C1（PB6=SCL / PB7=SDA），竖装 X 轴朝上 |
| 电机驱动 | TB6612 | 左轮 PA8/PB0/PB1，右轮 PA11/PA9/PA10 |
| 编码器 | 霍尔正交编码 | 左轮 TIM2（PA0/PA1），右轮 TIM3（PA6/PA7），4 倍频 |
| 显示 | SSD1306 OLED | 与 MPU6050 共用 I²C1 |
| 通信 | USART / 蓝牙 HC-05 | 串口遥控与调参 |
| 电源 | 自制降压板 | TPS54302（Buck 5V）+ ME6211C33（LDO 3.3V） |

## 工程目录

```
BalanceLab-RemoteMedian/
├── BalanceLab.ioc          # STM32CubeMX 配置
├── CMakeLists.txt          # 构建脚本
├── cmake/                  # 工具链（Arm GNU 交叉编译）
├── build-hc05.ps1          # 本机一键构建脚本
├── Core/                   # 外设初始化（CubeMX 生成）
├── Drivers/                # HAL 与 CMSIS
├── startup_stm32f103xb.s   # 启动文件
├── STM32F103xx_FLASH.ld    # 链接脚本（Flash 分页存储用）
├── User/
│   ├── App/                # 调度、遥测、显示、调参、动作记录
│   ├── Board/              # 硬件驱动：电机、编码器、IMU、串口、OLED、参数存储
│   ├── Config/             # car_config.h 集中参数
│   └── Control/            # 控制算法：姿态、PID、死区、串级、转向、横扫测试
└── Tests/                  # 分阶段调试数据与离线分析
```

## 编译与烧录

使用 CMake + Ninja + Arm GNU 工具链，在工程根目录执行：

```bash
cmake -S . -B build/HC05 -G Ninja \
  "-DCMAKE_TOOLCHAIN_FILE=cmake/balance-arm.cmake" \
  -DCMAKE_BUILD_TYPE=Debug \
  "-DCMAKE_C_FLAGS=-DGROUND_KP25 -DGROUND_DZ -DGROUND_KD1 -DGROUND_FEEDBACK"

cmake --build build/HC05
```

- 交叉编译工具链需加入 PATH；跨电脑使用请调整 `build-hc05.ps1` 与 VS Code 配置中的本机路径。
- 烧录使用 ST-Link SWD。

## 控制参数（默认值，Flash 内参数优先）

| 环 | Kp | Ki | Kd | 作用 |
|---|---|---|---|---|
| 直立环 | 55 | 0 | 2.5 | 两轮公共 PWM |
| 速度环 | 5.75 | 3 | 0 | 目标倾角（限幅 ±8°） |
| 转向环 | 30 | 2 | — | 左右轮 PWM 差 |

其它关键量：`PITCH_TRIM_DEG=4.0`（平衡零点补偿）、`PWM_LIMIT=650`（单轮占空比上限 65‰×10）、`DRIVE_ACCEL_HARD=18°`（行进退出阈值）。

## 使用注意事项

1. **上电前先确认动力隔离与支撑**，标定通过后小车可能自动平衡。
2. 上电静止采集约 150 组数据估计陀螺仪零偏，请保持车身静置。
3. 蓝牙行进时请确认串口波特率与上位机一致，`GET` 可读取当前生效参数。
4. 自制驱动板未完成带载验证，实车当前使用 TB6612 成品模块；修板时依次复核焊点、供电、使能（STBY）与故障指示（nFAULT）。

## 参考资料

- 算法学习：江协科技《PID 入门教程》（BV1G9zdYQEr3）及平衡车入门资料
- 底层工程由 STM32CubeMX 生成，HAL 与 CMSIS 许可随工程保留
- 调试数据与波形回放见仓库 `Tests/` 目录
