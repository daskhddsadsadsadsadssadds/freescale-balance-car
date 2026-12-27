# 两轮自平衡车 · 第一次项目考核

> 基于 STM32 的两轮自平衡小车完整项目交付仓库
> 主控 STM32F103C8T6 · MPU6050 姿态解算 · 编码器测速 · TB6612 驱动 · 蓝牙遥控

本仓库整合了中期考核前（`freescale-first-assessment`）与中期考核后（`freescale-balance-car`）两个阶段的全部成果，作为最终提交。

## 项目功能

- 两轮自主直立平衡：直立环（角度 PD）+ 速度环（速度 PI）串级控制
- 蓝牙/串口遥控：前进、后退、转向、原地调速
- PID 参数在线调节：串口改参数，Flash 双页存储 + CRC 校验，掉电不丢失
- 姿态解算：陀螺仪积分 + 加速度计互补滤波，含三帧中值滤波抑制平移尖峰
- 倾倒保护：融合角 ≥ 30° 或原始重力角 ≥ 60° 自动停止电机输出
- 电机死区补偿：低速区 smoothstep 平滑补强

## 目录结构

```
freescale-balance-car/
├── README.md                 ← 本文件
├── firmware/                 ← 最终版工程（BalanceLab-RemoteMedian）
├── firmware-legacy/          ← 旧版工程（BalanceLab，落地启动前）
├── hardware/                 ← 硬件设计：三块板 EDA + BOM + PDF 图纸
├── tests/                    ← 硬件与平衡控制测试数据
├── tools/                    ← 编译脚本 + 离线验证记录
├── demo/                     ← 实车运行演示视频
└── docs/
    ├── 考核要求/             ← 考核题目 PDF
    ├── 技术报告/             ← 最终版技术报告（PDF + Markdown）
    ├── 学习笔记/             ← 12 篇开发笔记 + PID 实验笔记
    ├── 调试报告/             ← 分阶段调试报告与日报
    ├── 交接文档/             ← 项目交接说明与状态
    └── 参考资料/             ← 原理图生成 HTML + 归档快照
```

## 快速开始

### 编译最终版固件

进入 `firmware/`，使用 CMake + Ninja + Arm GNU 工具链：

```bash
cd firmware
cmake -S . -B build/HC05 -G Ninja \
  "-DCMAKE_TOOLCHAIN_FILE=cmake/balance-arm.cmake" \
  -DCMAKE_BUILD_TYPE=Debug \
  "-DCMAKE_C_FLAGS=-DGROUND_KP25 -DGROUND_DZ -DGROUND_KD1 -DGROUND_FEEDBACK"
cmake --build build/HC05
```

交叉编译工具链需加入 PATH；跨电脑使用请调整 `build-hc05.ps1` 与 `.vscode` 配置中的本机路径。

### 硬件配置

| 模块 | 型号 / 方案 |
|---|---|
| 主控 | STM32F103C8T6 核心板 |
| IMU | MPU6050（I²C1，竖装 X 轴朝上） |
| 电机驱动 | TB6612（左轮 PA8/PB0/PB1，右轮 PA11/PA9/PA10） |
| 编码器 | 霍尔正交编码（左 TIM2，右 TIM3，4 倍频） |
| 显示 | SSD1306 OLED（与 MPU6050 共用 I²C1） |
| 电源 | 自制降压板（TPS54302 Buck + ME6211C33 LDO） |

## 使用注意事项

1. 上电前先确认动力隔离与支撑，标定通过后小车可能自动平衡。
2. 上电静止采集约 150 组数据估计陀螺仪零偏，请保持车身静置。
3. 自制驱动板未完成带载验证，实车当前使用 TB6612 成品模块。
4. 详细调参指南见 `firmware/HC05调参指南.md` 与 `firmware/手机遥控指南.md`。

## 阶段说明

- **中期考核前**：方案选型、三块板 PCB 设计（DRV8701 驱动方案）、底层驱动与姿态解算。
- **中期考核后**：切换 TB6612 驱动、落地平衡调优、蓝牙遥控、行进 bug 排查（三帧中值滤波）、最终归档。

完整开发过程见 `docs/调试报告/` 与 `docs/学习笔记/`。早期独立仓库 `freescale-first-assessment` 已归档，本仓库为唯一最终交付。

## 参考资料

- 算法学习：江协科技《PID 入门教程》（BV1G9zdYQEr3）及平衡车入门资料
- 底层工程由 STM32CubeMX 生成，HAL 与 CMSIS 许可随工程保留
- 代码开发与文档整理使用了 AI 辅助
