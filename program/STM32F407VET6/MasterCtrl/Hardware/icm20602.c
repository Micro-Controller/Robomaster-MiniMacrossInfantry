/**
  ******************************************************************************
  * @file    icm20602.c
  * @brief   ICM-20602 六轴 IMU 驱动 + Mahony 姿态解算 + 定时器中断调度
  *          —— 单 .h / .c 一体化库
  *
  * 目录:
  *   1) 内部静态变量与工具函数
  *   2) 传感器寄存器读写
  *   3) 传感器初始化与运行时配置
  *   4) 数据读取与陀螺零偏校准
  *   5) Mahony 姿态解算
  *   6) 定时器中断调度与对外接口
  ******************************************************************************
  */

#include "icm20602.h"
#include <math.h>
#include <stdio.h>

/* ============================================================================
 * 1) 内部静态变量与工具函数
 * ========================================================================== */

/* 片选控制 */
static inline void cs_low(icm20602_t *dev)
{
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}

static inline void cs_high(icm20602_t *dev)
{
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

/* 量程 -> 灵敏度查表 */
static float gyro_sens_of(icm20602_gyro_range_t range)
{
    switch (range) {
        case ICM20602_GYRO_RANGE_250DPS:  return ICM20602_GYRO_SENS_250DPS;
        case ICM20602_GYRO_RANGE_500DPS:  return ICM20602_GYRO_SENS_500DPS;
        case ICM20602_GYRO_RANGE_1000DPS: return ICM20602_GYRO_SENS_1000DPS;
        default:                          return ICM20602_GYRO_SENS_2000DPS;
    }
}

static float accel_sens_of(icm20602_accel_range_t range)
{
    switch (range) {
        case ICM20602_ACCEL_RANGE_2G:  return ICM20602_ACCEL_SENS_2G;
        case ICM20602_ACCEL_RANGE_4G:  return ICM20602_ACCEL_SENS_4G;
        case ICM20602_ACCEL_RANGE_8G:  return ICM20602_ACCEL_SENS_8G;
        default:                       return ICM20602_ACCEL_SENS_16G;
    }
}

/* ============================================================================
 * 2) 传感器寄存器读写
 *
 * ICM-20602 的 SPI 读时序: 第 1 个字节是地址(bit7=1), 第 2 个字节起才是寄存器
 * 内容。因此一次 TransmitReceive 发送 [地址, 0x00, 0x00 ...], 接收缓冲的第 1
 * 个字节丢弃, 第 2 个字节起即为 reg, reg+1, reg+2 ... (与 InvenSense 参考实现一致)
 * ========================================================================== */

uint8_t icm20602_read_reg(icm20602_t *dev, uint8_t reg)
{
    uint8_t tx[2] = { (uint8_t)(reg | ICM20602_SPI_READ), 0x00 };
    uint8_t rx[2] = { 0x00, 0x00 };

    cs_low(dev);
    HAL_SPI_TransmitReceive(dev->hspi, tx, rx, 2, ICM20602_SPI_TIMEOUT);
    cs_high(dev);

    return rx[1];
}

void icm20602_read_regs(icm20602_t *dev, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint8_t tx[15] = {0};
    uint8_t rx[15] = {0};
    uint16_t i;

    if (len > 14U) {
        len = 14U;                     /* 本库单次最多 14 字节 */
    }

    tx[0] = (uint8_t)(reg | ICM20602_SPI_READ);

    cs_low(dev);
    HAL_SPI_TransmitReceive(dev->hspi, tx, rx, (uint16_t)(len + 1U), ICM20602_SPI_TIMEOUT);
    cs_high(dev);

    for (i = 0; i < len; i++) {
        buf[i] = rx[i + 1];
    }
}

void icm20602_write_reg(icm20602_t *dev, uint8_t reg, uint8_t data)
{
    uint8_t buf[2];

    buf[0] = (uint8_t)(reg & 0x7F);    /* bit7 = 0 表示写 */
    buf[1] = data;

    cs_low(dev);
    HAL_SPI_Transmit(dev->hspi, buf, 2, ICM20602_SPI_TIMEOUT);
    cs_high(dev);
}

/* ============================================================================
 * 3) 传感器初始化与运行时配置
 * ========================================================================== */

uint8_t icm20602_init(icm20602_t *dev, SPI_HandleTypeDef *hspi,
                      GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    dev->hspi    = hspi;
    dev->cs_port = cs_port;
    dev->cs_pin  = cs_pin;

    cs_high(dev);                     /* 片选空闲拉高 */
    HAL_Delay(10);

    HAL_Delay(100);                   /* 上电后需 >=100ms 才能访问寄存器 */

    /* 1) 软复位 */
    icm20602_write_reg(dev, ICM20602_REG_PWR_MGMT_1, ICM20602_PWR_RESET);
    HAL_Delay(100);

    /* 2) 唤醒 + 自动选择 PLL 时钟 (比内部振荡器稳定) */
    icm20602_write_reg(dev, ICM20602_REG_PWR_MGMT_1, ICM20602_PWR_WAKE_PLL);
    HAL_Delay(10);

    /* 3) 使能全部陀螺仪轴与加速度轴 */
    icm20602_write_reg(dev, ICM20602_REG_PWR_MGMT_2, 0x00);

    /* 4) SPI 模式下禁用 I2C 接口, 防止通信模式切换 */
    icm20602_write_reg(dev, ICM20602_REG_USER_CTRL, ICM20602_USERCTRL_I2C_IF_DIS);

    /* 5) 校验器件 ID */
    dev->who_am_i = icm20602_read_reg(dev, ICM20602_REG_WHO_AM_I);
#if (ICM20602_SKIP_ID_CHECK == 0)
    if (dev->who_am_i != ICM20602_WHO_AM_I_VALUE &&
        dev->who_am_i != ICM20602_WHO_AM_I_COMPAT) {
        return ICM20602_ERROR;
    }
#endif

    /* 6) 默认配置: 陀螺 ±2000dps / 加速 ±8g (抗饱和优先), 低通 41Hz/44Hz, 采样率 1kHz */
    dev->gyro_range  = ICM20602_GYRO_RANGE_2000DPS;
    dev->accel_range = ICM20602_ACCEL_RANGE_8G;
    dev->gyro_dlpf   = ICM20602_GYRO_DLPF_41HZ;
    dev->accel_dlpf  = ICM20602_ACCEL_DLPF_44HZ;
    dev->smplrt_div  = 0;

    dev->gyro_sens  = gyro_sens_of(dev->gyro_range);
    dev->accel_sens = accel_sens_of(dev->accel_range);

    icm20602_write_reg(dev, ICM20602_REG_CONFIG,        (uint8_t)dev->gyro_dlpf);
    icm20602_write_reg(dev, ICM20602_REG_ACCEL_CONFIG2, (uint8_t)dev->accel_dlpf);
    icm20602_write_reg(dev, ICM20602_REG_GYRO_CONFIG,   (uint8_t)dev->gyro_range);
    icm20602_write_reg(dev, ICM20602_REG_ACCEL_CONFIG,  (uint8_t)dev->accel_range);
    icm20602_write_reg(dev, ICM20602_REG_SMPLRT_DIV,    dev->smplrt_div);

    /* 7) 清零零偏 */
    dev->gyro_offset_dps[0] = 0.0f;
    dev->gyro_offset_dps[1] = 0.0f;
    dev->gyro_offset_dps[2] = 0.0f;

    return ICM20602_OK;
}

void icm20602_set_gyro_range(icm20602_t *dev, icm20602_gyro_range_t range)
{
    dev->gyro_range = range;
    dev->gyro_sens  = gyro_sens_of(range);
    icm20602_write_reg(dev, ICM20602_REG_GYRO_CONFIG, (uint8_t)range);
}

void icm20602_set_accel_range(icm20602_t *dev, icm20602_accel_range_t range)
{
    dev->accel_range = range;
    dev->accel_sens  = accel_sens_of(range);
    icm20602_write_reg(dev, ICM20602_REG_ACCEL_CONFIG, (uint8_t)range);
}

void icm20602_set_dlpf(icm20602_t *dev, icm20602_gyro_dlpf_t gyro_dlpf,
                       icm20602_accel_dlpf_t accel_dlpf)
{
    dev->gyro_dlpf  = gyro_dlpf;
    dev->accel_dlpf = accel_dlpf;
    icm20602_write_reg(dev, ICM20602_REG_CONFIG,        (uint8_t)gyro_dlpf);
    icm20602_write_reg(dev, ICM20602_REG_ACCEL_CONFIG2, (uint8_t)accel_dlpf);
}

void icm20602_set_sample_rate_div(icm20602_t *dev, uint8_t smplrt_div)
{
    dev->smplrt_div = smplrt_div;
    icm20602_write_reg(dev, ICM20602_REG_SMPLRT_DIV, smplrt_div);
}

/* ============================================================================
 * 4) 数据读取与陀螺零偏校准
 * ========================================================================== */

uint8_t icm20602_read_all(icm20602_t *dev)
{
    uint8_t buf[14];
    uint8_t i;
    icm20602_data_t *d = &dev->data;

    /* 0x3B ~ 0x48 连续 14 字节: 加速 X/Y/Z, 温度, 陀螺 X/Y/Z */
    icm20602_read_regs(dev, ICM20602_REG_ACCEL_XOUT_H, buf, 14);

    d->accel_raw[0] = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    d->accel_raw[1] = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    d->accel_raw[2] = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    d->temp_raw     = (int16_t)(((uint16_t)buf[6]  << 8) | buf[7]);
    d->gyro_raw[0]  = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    d->gyro_raw[1]  = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    d->gyro_raw[2]  = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    for (i = 0; i < 3; i++) {
        d->accel_g[i]   = (float)d->accel_raw[i] / dev->accel_sens;
        d->gyro_dps[i]  = (float)d->gyro_raw[i] / dev->gyro_sens
                          - dev->gyro_offset_dps[i];
        d->gyro_rads[i] = d->gyro_dps[i] * ICM20602_DEG_TO_RAD;
    }

    d->temp_c = (float)d->temp_raw / ICM20602_TEMP_SENSITIVITY
                + ICM20602_TEMP_ROOM_OFFSET;

    return ICM20602_OK;
}

void icm20602_calibrate_gyro(icm20602_t *dev, uint16_t samples)
{
    int32_t sum[3] = {0, 0, 0};
    uint16_t i;

    if (samples == 0) {
        samples = 500;                /* 1kHz 下约 0.5s */
    }

    /* 校准期间先清零零偏, 保证累加的是原始值 */
    dev->gyro_offset_dps[0] = 0.0f;
    dev->gyro_offset_dps[1] = 0.0f;
    dev->gyro_offset_dps[2] = 0.0f;

    for (i = 0; i < samples; i++) {
        icm20602_read_all(dev);
        sum[0] += dev->data.gyro_raw[0];
        sum[1] += dev->data.gyro_raw[1];
        sum[2] += dev->data.gyro_raw[2];
        HAL_Delay(1);
    }

    dev->gyro_offset_dps[0] = ((float)sum[0] / (float)samples) / dev->gyro_sens;
    dev->gyro_offset_dps[1] = ((float)sum[1] / (float)samples) / dev->gyro_sens;
    dev->gyro_offset_dps[2] = ((float)sum[2] / (float)samples) / dev->gyro_sens;
}

/* ============================================================================
 * 5) Mahony 姿态解算
 *    算法出自 R. Mahony, "Nonlinear Complementary Filters on the Special
 *    Orthogonal Group", IEEE TAC, 2008
 *
 *    坐标系: 机体坐标系, Z 轴向上; 静止水平时加速度计 Z 轴输出 +1g
 *    欧拉角: roll 绕 X, pitch 绕 Y, yaw 绕 Z
 * ========================================================================== */

void icm20602_reset_attitude(icm20602_t *dev)
{
    dev->q0 = 1.0f;
    dev->q1 = 0.0f;
    dev->q2 = 0.0f;
    dev->q3 = 0.0f;

    dev->integral_fb_x = 0.0f;
    dev->integral_fb_y = 0.0f;
    dev->integral_fb_z = 0.0f;

    dev->roll  = 0.0f;
    dev->pitch = 0.0f;
    dev->yaw   = 0.0f;
}

void icm20602_set_gain(icm20602_t *dev, float two_kp, float two_ki)
{
    dev->two_kp = (two_kp > 0.0f) ? two_kp : ICM20602_DEFAULT_TWO_KP;
    dev->two_ki = (two_ki > 0.0f) ? two_ki : ICM20602_DEFAULT_TWO_KI;
}

void icm20602_update(icm20602_t *dev, float dt)
{
    float gx, gy, gz;
    float ax, ay, az;
    float recip_norm;
    float half_vx, half_vy, half_vz;   /* 估算重力方向(机体系)的一半 */
    float half_ex, half_ey, half_ez;   /* 实测与估算方向叉积误差的一半 */
    float qa, qb, qc, qd;              /* 积分前四元数暂存 */

    if ((dev == NULL) || (dev->inited == 0)) {
        return;
    }

    /* 读传感器, 换算到 rad/s 与 g */
    icm20602_read_all(dev);

    gx = dev->data.gyro_rads[0];
    gy = dev->data.gyro_rads[1];
    gz = dev->data.gyro_rads[2];
    ax = dev->data.accel_g[0];
    ay = dev->data.accel_g[1];
    az = dev->data.accel_g[2];

    /* 加速度有效(非全零)时才用于修正, 避免自由落体时姿态发散 */
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

        /* 加速度归一化 */
        recip_norm = 1.0f / sqrtf(ax * ax + ay * ay + az * az);
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        /* 由当前四元数估算重力在机体坐标系中的方向 */
        half_vx = dev->q1 * dev->q3 - dev->q0 * dev->q2;
        half_vy = dev->q0 * dev->q1 + dev->q2 * dev->q3;
        half_vz = dev->q0 * dev->q0 - 0.5f + dev->q3 * dev->q3;

        /* 叉积误差 */
        half_ex = (ay * half_vz - az * half_vy);
        half_ey = (az * half_vx - ax * half_vz);
        half_ez = (ax * half_vy - ay * half_vx);

        /* 积分反馈: 自动补偿陀螺零偏 */
        if (dev->two_ki > 0.0f) {
            dev->integral_fb_x += dev->two_ki * half_ex * dt;
            dev->integral_fb_y += dev->two_ki * half_ey * dt;
            dev->integral_fb_z += dev->two_ki * half_ez * dt;

            gx += dev->integral_fb_x;
            gy += dev->integral_fb_y;
            gz += dev->integral_fb_z;
        } else {
            dev->integral_fb_x = 0.0f;
            dev->integral_fb_y = 0.0f;
            dev->integral_fb_z = 0.0f;
        }

        /* 比例反馈 */
        gx += dev->two_kp * half_ex;
        gy += dev->two_kp * half_ey;
        gz += dev->two_kp * half_ez;
    }

    /* 一阶欧拉法积分四元数: q' = q + 0.5 * q (x) [0, gx, gy, gz] * dt */
    gx *= (0.5f * dt);
    gy *= (0.5f * dt);
    gz *= (0.5f * dt);

    qa = dev->q0; qb = dev->q1; qc = dev->q2; qd = dev->q3;
    dev->q0 += (-qb * gx - qc * gy - qd * gz);
    dev->q1 += ( qa * gx + qc * gz - qd * gy);
    dev->q2 += ( qa * gy - qb * gz + qd * gx);
    dev->q3 += ( qa * gz + qb * gy - qc * gx);

    /* 归一化 */
    recip_norm = 1.0f / sqrtf(dev->q0 * dev->q0 + dev->q1 * dev->q1 +
                              dev->q2 * dev->q2 + dev->q3 * dev->q3);
    dev->q0 *= recip_norm;
    dev->q1 *= recip_norm;
    dev->q2 *= recip_norm;
    dev->q3 *= recip_norm;

    /* 输出欧拉角 */
    {
        float q0 = dev->q0, q1 = dev->q1, q2 = dev->q2, q3 = dev->q3;
        float sinp;

        dev->roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                           1.0f - 2.0f * (q1 * q1 + q2 * q2)) * ICM20602_RAD_TO_DEG;

        sinp = 2.0f * (q0 * q2 - q3 * q1);
        if (sinp > 1.0f)  sinp = 1.0f;      /* 限幅, 防止 asinf 越界 */
        if (sinp < -1.0f) sinp = -1.0f;
        dev->pitch = asinf(sinp) * ICM20602_RAD_TO_DEG;

        dev->yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                          1.0f - 2.0f * (q2 * q2 + q3 * q3)) * ICM20602_RAD_TO_DEG;
    }

    dev->sample_count++;
    dev->new_data = 1;
}

/* ============================================================================
 * 6) 对外接口
 * ========================================================================== */

uint8_t icm20602_begin(icm20602_t *dev, SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *cs_port, uint16_t cs_pin,
                       TIM_HandleTypeDef *htim)
{
    if ((dev == NULL) || (htim == NULL)) {
        return ICM20602_ERROR;
    }

    dev->inited = 0;

    /* 1) 传感器初始化 (内含约 210ms 复位/等待) */
    if (icm20602_init(dev, hspi, cs_port, cs_pin) != ICM20602_OK) {
        return ICM20602_ERROR;
    }

    /* 2) 上电稳定后做陀螺零偏校准, 期间必须静止 */
    HAL_Delay(200);
    icm20602_calibrate_gyro(dev, 500);

    /* 3) 解算器初始化 */
    icm20602_set_gain(dev, ICM20602_DEFAULT_TWO_KP, ICM20602_DEFAULT_TWO_KI);
    icm20602_reset_attitude(dev);

    dev->sample_count = 0;
    dev->new_data     = 0;
    dev->inited       = 1;

    /* 4) 启动定时器, 中断回调由主程序实现并调用 icm20602_update() */
    HAL_TIM_Base_Start_IT(htim);

    return ICM20602_OK;
}

void icm20602_get_euler(icm20602_t *dev, float *roll, float *pitch, float *yaw)
{
    if (dev == NULL) {
        return;
    }
    if (roll)  *roll  = dev->roll;
    if (pitch) *pitch = dev->pitch;
    if (yaw)   *yaw   = dev->yaw;
}

void icm20602_get_quaternion(icm20602_t *dev, float q[4])
{
    if ((dev == NULL) || (q == NULL)) {
        return;
    }
    q[0] = dev->q0;
    q[1] = dev->q1;
    q[2] = dev->q2;
    q[3] = dev->q3;
}

void icm20602_print(icm20602_t *dev)
{
    if (dev == NULL) {
        return;
    }
    printf("%7.2f %7.2f %7.2f\r\n",
           dev->roll, dev->pitch, dev->yaw);
}
