/**
 * @file    imu.c
 * @brief   姿态传感器底层读写，I2C1 使用 PB6 / PB7。
 *
 * 按寄存器地址识别各字段，原始数据以高字节在前的顺序存放。
 */
#include "imu.h"
#include "i2c.h"

/* 01 · 总线及寄存器地址 ------------------------------------------------- */
/* HAL 使用左移一位的器件地址。AD0 接地时，7 位地址为 0x68。 */
#define MPU_ADDRESS       (0x68U << 1)
#define IO_TIMEOUT_MS     3U     /* 单次访问超时，单位 ms */
#define REG_POWER         0x6BU
#define REG_ID            0x75U
#define REG_FILTER        0x1AU
#define REG_GYRO          0x1BU
#define REG_ACCEL         0x1CU
#define REG_DATA          0x3BU

/* 02 · 总线访问。统一将 HAL_OK 转成 true，调用方只检查成功与否。 */
static bool read_bytes(uint8_t reg, uint8_t *data, uint16_t size)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                            data, size, IO_TIMEOUT_MS) == HAL_OK;
}

static bool write_byte(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                             &value, 1U, IO_TIMEOUT_MS) == HAL_OK;
}

/* 03 · 识别芯片、软复位、唤醒并设定量程 ---------------------------------- */
bool imu_start(void)
{
    uint8_t id = 0U;
    HAL_Delay(100U);
    /* 0x68 对应 MPU6050，0x70 对应 MPU6500。芯片编号与总线地址是两个概念。 */
    if (!read_bytes(REG_ID, &id, 1U) || (id != 0x68U && id != 0x70U))
    {
        return false;
    }
    /* 先复位，再等待器件重新就绪。这些延时只在启动阶段执行。 */
    if (!write_byte(REG_POWER, 0x80U))
    {
        return false;
    }
    HAL_Delay(100U);
    if (!write_byte(REG_POWER, 0x01U))
    {
        return false;
    }
    HAL_Delay(50U);
    /* MPU6050 / MPU6500：低通滤波，陀螺仪 ±250 °/s，加速度计 ±2 g。 */
    return write_byte(REG_FILTER, 0x03U) && write_byte(REG_GYRO, 0U) &&
           write_byte(REG_ACCEL, 0U);
}

/* 04 · 连续读取 14 字节，合并高低字节后恢复有符号读数 ---------------------- */
static int16_t signed_word(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

/* 调试窗口：按 AX、AY、AZ、GX、GY、GZ 排列，供 ST-LINK 架空检查安装轴向。
 * 保留计数原值，不修改标定值，也不改变定时器或电机控制。 */
static volatile int16_t imu_axes[6];

void imu_copy_axes(int16_t axes[6])
{
    for (unsigned i = 0; i < 6U; ++i) { axes[i] = imu_axes[i]; }
}

bool imu_read(ImuSample *sample)
{
    /* 每项占两个字节，因此 AX 起于 0，AY 起于 2，GZ 起于 12。 */
    uint8_t data[14];
    if (!read_bytes(REG_DATA, data, sizeof(data)))
    {
        return false;
    }
    /* 一次读完同一帧，按 AX、AY、AZ、温度、GX、GY、GZ 的顺序取数。 */
    imu_axes[0] = signed_word(&data[0]);
    imu_axes[1] = signed_word(&data[2]);
    imu_axes[2] = signed_word(&data[4]);
    imu_axes[3] = signed_word(&data[8]);
    imu_axes[4] = signed_word(&data[10]);
    imu_axes[5] = signed_word(&data[12]);
    /* 实车前倾时 AY 变负、GZ 为正。选取同一帧的三个分量，外加横滚 GY。 */
    sample->ax = imu_axes[0];
    sample->ay = imu_axes[1];
    sample->gz = imu_axes[5];
    sample->gy = imu_axes[4];
    sample->gx = imu_axes[3];
    return true;
}
