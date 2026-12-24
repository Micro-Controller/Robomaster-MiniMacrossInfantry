/**
  ******************************************************************************
  * @file    icm20602.h
  * @brief   ICM-20602 六轴 IMU 驱动 + Mahony 姿态解算 + 定时器中断调度
  *          —— 单 .h / .c 一体化库, 直接加入 CubeMX 工程即可使用
  *
  * ----------------------------------------------------------------------------
  * 硬件连接 (STM32F407VET6 + SPI1)
  * ----------------------------------------------------------------------------
  *   ICM-20602 VDD      -> 3.3V
  *   ICM-20602 GND      -> GND
  *   ICM-20602 SCL/SPC  -> PA5 (SPI1_SCK)
  *   ICM-20602 SDA/SDI  -> PA7 (SPI1_MOSI)
  *   ICM-20602 AD0/SDO  -> PA6 (SPI1_MISO)
  *   ICM-20602 CS       -> PA4 (普通 GPIO 输出)
  *
  * ----------------------------------------------------------------------------
  * CubeMX 配置要点
  * ----------------------------------------------------------------------------
  *   SPI1 : Mode = Full-Duplex Master
  *          Data Size = 8 Bits, First Bit = MSB First
  *          Clock Polarity = High, Clock Phase = 2nd Edge   => SPI Mode 3, 必须
  *          Prescaler = 32 (2.625Mbps) 或 16 (5.25Mbps), 不可超过 10MHz
  *          Hardware NSS Signal = Disable, NSS Signal Type = Software
  *   PA4  : GPIO_Output, 初始电平 High
  *   TIM6 : Internal Clock, Prescaler = 83, Counter Period = 999 (1kHz)
  *          并勾选 NVIC 的 TIM6 global interrupt
  *
  * ----------------------------------------------------------------------------
  * 使用方法 (main.c 的 USER CODE 区)
  * ----------------------------------------------------------------------------
  *   Includes 区 :  #include "icm20602.h"
  *   USER CODE 0 :  icm20602_t imu;
  *   USER CODE 2 :  icm20602_begin(&imu, &hspi1, GPIOA, GPIO_PIN_4, &htim6);
  *   while(1)    :  if (imu.new_data) { imu.new_data = 0; icm20602_print(&imu); }
  *
  * 说明:
  *   - 定时器中断回调需由主程序实现 (见下方示例), 库内不再定义
  *     HAL_TIM_PeriodElapsedCallback, 可与其他定时器共用同一个回调
  *   - icm20602_update() 必须在 1kHz 中断里调用, dt 固定 0.001f
  *   - icm20602_begin() 内部会做陀螺零偏校准, 调用后约 1s 内须保持静止
  *   - 打印 %f 需开启 CubeMX 的 "Use float with printf", GCC 另加链接参数 -u _printf_float
  *
  * 中断回调写法 (放 main.c 的 USER CODE 0 或 4 区):
  *   void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
  *   {
  *       if (htim->Instance == TIM6) {
  *           icm20602_update(&imu, ICM20602_DEFAULT_DT);
  *       }
  *   }
  ******************************************************************************
  */

#ifndef __ICM20602_H
#define __ICM20602_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ============================================================================
 * 一、常量与寄存器定义
 * ========================================================================== */

#define ICM20602_WHO_AM_I_VALUE          0x12U    /* 正品 ICM-20602 的 WHO_AM_I */
#define ICM20602_WHO_AM_I_COMPAT         0x2EU    /* 兼容模块实测 ID (寄存器布局一致) */
/* 置 1 则完全跳过 ID 校验, begin() 不会因 ID 不符而中止 */
#define ICM20602_SKIP_ID_CHECK           0
#define ICM20602_SPI_READ                0x80U    /* 地址字节 bit7=1 读 */
#define ICM20602_SPI_TIMEOUT             100U     /* SPI 传输超时 (ms) */
#define ICM20602_OK                      0U
#define ICM20602_ERROR                   1U

#define ICM20602_DEG_TO_RAD              0.0174532925f
#define ICM20602_RAD_TO_DEG              57.2957795f

#define ICM20602_DEFAULT_DT              0.001f   /* 默认 1kHz 解算周期 (s) */
#define ICM20602_DEFAULT_TWO_KP          2.0f     /* 比例增益 x2 */
#define ICM20602_DEFAULT_TWO_KI          0.0f     /* 积分增益 x2, 设 0.005~0.02 可自动补零偏 */

/* 寄存器地址 */
#define ICM20602_REG_SMPLRT_DIV          0x19U
#define ICM20602_REG_CONFIG              0x1A     /* 陀螺仪低通滤波 DLPF_CFG[2:0] */
#define ICM20602_REG_GYRO_CONFIG         0x1B     /* 陀螺仪量程 FS_SEL[4:3] */
#define ICM20602_REG_ACCEL_CONFIG        0x1C     /* 加速度量程 AFS_SEL[4:3] */
#define ICM20602_REG_ACCEL_CONFIG2       0x1D     /* 加速度低通滤波 A_DLPF_CFG[2:0] */
#define ICM20602_REG_INT_ENABLE          0x38
#define ICM20602_REG_INT_STATUS          0x3A
#define ICM20602_REG_ACCEL_XOUT_H        0x3B     /* 以下 14 字节连续: 加速6 + 温度2 + 陀螺6 */
#define ICM20602_REG_ACCEL_XOUT_L        0x3C
#define ICM20602_REG_ACCEL_YOUT_H        0x3D
#define ICM20602_REG_ACCEL_YOUT_L        0x3E
#define ICM20602_REG_ACCEL_ZOUT_H        0x3F
#define ICM20602_REG_ACCEL_ZOUT_L        0x40
#define ICM20602_REG_TEMP_OUT_H          0x41
#define ICM20602_REG_TEMP_OUT_L          0x42
#define ICM20602_REG_GYRO_XOUT_H         0x43
#define ICM20602_REG_GYRO_XOUT_L         0x44
#define ICM20602_REG_GYRO_YOUT_H         0x45
#define ICM20602_REG_GYRO_YOUT_L         0x46
#define ICM20602_REG_GYRO_ZOUT_H         0x47
#define ICM20602_REG_GYRO_ZOUT_L         0x48
#define ICM20602_REG_SIGNAL_PATH_RESET   0x68
#define ICM20602_REG_ACCEL_INTEL_CTRL    0x69
#define ICM20602_REG_USER_CTRL           0x6A     /* bit4 = I2C_IF_DIS, SPI 模式置 1 */
#define ICM20602_REG_PWR_MGMT_1          0x6B
#define ICM20602_REG_PWR_MGMT_2          0x6C
#define ICM20602_REG_WHO_AM_I            0x75

#define ICM20602_PWR_RESET               0x80U    /* 软复位 */
#define ICM20602_PWR_WAKE_PLL            0x01U    /* 唤醒 + 自动选择 PLL 时钟 */
#define ICM20602_USERCTRL_I2C_IF_DIS     0x10U    /* SPI 模式禁用 I2C 接口 */

/* 陀螺仪灵敏度: LSB/(deg/s) */
#define ICM20602_GYRO_SENS_250DPS        131.0f
#define ICM20602_GYRO_SENS_500DPS        65.5f
#define ICM20602_GYRO_SENS_1000DPS       32.8f
#define ICM20602_GYRO_SENS_2000DPS       16.4f

/* 加速度灵敏度: LSB/g */
#define ICM20602_ACCEL_SENS_2G           16384.0f
#define ICM20602_ACCEL_SENS_4G           8192.0f
#define ICM20602_ACCEL_SENS_8G           4096.0f
#define ICM20602_ACCEL_SENS_16G          2048.0f

/* 温度换算: T(degC) = TEMP_OUT / 326.8 + 25 */
#define ICM20602_TEMP_SENSITIVITY        326.8f
#define ICM20602_TEMP_ROOM_OFFSET        25.0f

/* ============================================================================
 * 二、配置枚举
 * ========================================================================== */

/** 陀螺仪量程 (GYRO_CONFIG.FS_SEL[4:3]) */
typedef enum {
    ICM20602_GYRO_RANGE_250DPS  = 0x00,
    ICM20602_GYRO_RANGE_500DPS  = 0x08,
    ICM20602_GYRO_RANGE_1000DPS = 0x10,
    ICM20602_GYRO_RANGE_2000DPS = 0x18
} icm20602_gyro_range_t;

/** 加速度量程 (ACCEL_CONFIG.AFS_SEL[4:3]) */
typedef enum {
    ICM20602_ACCEL_RANGE_2G  = 0x00,
    ICM20602_ACCEL_RANGE_4G  = 0x08,
    ICM20602_ACCEL_RANGE_8G  = 0x10,
    ICM20602_ACCEL_RANGE_16G = 0x18
} icm20602_accel_range_t;

/** 陀螺仪数字低通滤波 3dB 带宽 (CONFIG.DLPF_CFG[2:0]) */
typedef enum {
    ICM20602_GYRO_DLPF_250HZ  = 0x00,
    ICM20602_GYRO_DLPF_184HZ  = 0x01,
    ICM20602_GYRO_DLPF_92HZ   = 0x02,
    ICM20602_GYRO_DLPF_41HZ   = 0x03,
    ICM20602_GYRO_DLPF_20HZ   = 0x04,
    ICM20602_GYRO_DLPF_10HZ   = 0x05,
    ICM20602_GYRO_DLPF_5HZ    = 0x06,
    ICM20602_GYRO_DLPF_3600HZ = 0x07
} icm20602_gyro_dlpf_t;

/** 加速度数字低通滤波 (ACCEL_CONFIG2.A_DLPF_CFG[2:0]) */
typedef enum {
    ICM20602_ACCEL_DLPF_218HZ = 0x00,
    ICM20602_ACCEL_DLPF_99HZ  = 0x02,
    ICM20602_ACCEL_DLPF_44HZ  = 0x03,
    ICM20602_ACCEL_DLPF_21HZ  = 0x04,
    ICM20602_ACCEL_DLPF_10HZ  = 0x05,
    ICM20602_ACCEL_DLPF_5HZ   = 0x06,
    ICM20602_ACCEL_DLPF_420HZ = 0x07
} icm20602_accel_dlpf_t;

/* ============================================================================
 * 三、数据结构
 * ========================================================================== */

/** 一次读取得到的传感器数据 */
typedef struct {
    int16_t accel_raw[3];      /* 加速度原始值 */
    int16_t gyro_raw[3];       /* 陀螺仪原始值 */
    int16_t temp_raw;          /* 温度原始值 */
    float   accel_g[3];        /* 加速度 (g) */
    float   gyro_dps[3];       /* 角速度 (deg/s), 已扣零偏 */
    float   gyro_rads[3];      /* 角速度 (rad/s) */
    float   temp_c;            /* 温度 (degC) */
} icm20602_data_t;

/**
  * 统一句柄: 硬件配置 + 传感器数据 + Mahony 解算状态 + 运行标志
  * 整个库只需要这一个实例
  */
typedef struct {
    /* --- 硬件 --- */
    SPI_HandleTypeDef     *hspi;
    GPIO_TypeDef          *cs_port;
    uint16_t               cs_pin;

    /* --- 配置 --- */
    icm20602_gyro_range_t  gyro_range;
    icm20602_accel_range_t accel_range;
    icm20602_gyro_dlpf_t   gyro_dlpf;
    icm20602_accel_dlpf_t  accel_dlpf;
    uint8_t                smplrt_div;        /* 采样率 = 1kHz/(1+该值) */
    float                  gyro_sens;         /* LSB/(deg/s) */
    float                  accel_sens;        /* LSB/g */
    float                  gyro_offset_dps[3];/* 陀螺零偏 (dps) */
    uint8_t                who_am_i;

    /* --- 传感器数据 --- */
    icm20602_data_t        data;

    /* --- Mahony 解算状态 --- */
    float q0, q1, q2, q3;                     /* 四元数 (机体 -> 大地) */
    float integral_fb_x, integral_fb_y, integral_fb_z;
    float two_kp;                             /* 比例增益 x2 */
    float two_ki;                             /* 积分增益 x2 */
    float roll, pitch, yaw;                   /* 欧拉角 (deg) */

    /* --- 运行状态 --- */
    volatile uint32_t sample_count;           /* 解算次数 */
    volatile uint8_t  new_data;               /* 有新姿态置 1, 主循环消费后清零 */
    uint8_t           inited;
} icm20602_t;

/* ============================================================================
 * 四、接口
 * ========================================================================== */

/* ---- 底层寄存器访问 (一般无需直接调用) ---- */
uint8_t icm20602_read_reg(icm20602_t *dev, uint8_t reg);
void    icm20602_read_regs(icm20602_t *dev, uint8_t reg, uint8_t *buf, uint16_t len);
void    icm20602_write_reg(icm20602_t *dev, uint8_t reg, uint8_t data);

/**
  * @brief  只初始化传感器 (不启动定时器, 不解算)
  * @retval ICM20602_OK / ICM20602_ERROR (WHO_AM_I 校验失败, 可从 dev->who_am_i 查看到实测值)
  * @note   内部含软复位与等待, 约 210ms
  */
uint8_t icm20602_init(icm20602_t *dev, SPI_HandleTypeDef *hspi,
                      GPIO_TypeDef *cs_port, uint16_t cs_pin);

/**
  * @brief  一步到位: 传感器初始化 + 陀螺零偏校准 + 解算器初始化 + 启动定时器中断
  * @param  htim 周期触发用的定时器句柄 (如 &htim6), 频率须为 1kHz
  * @retval ICM20602_OK / ICM20602_ERROR
  * @note   调用后约 1s 内须保持静止; 中断回调由本库提供, main.c 不用再写
  */
uint8_t icm20602_begin(icm20602_t *dev, SPI_HandleTypeDef *hspi,
                       GPIO_TypeDef *cs_port, uint16_t cs_pin,
                       TIM_HandleTypeDef *htim);

/** @brief 设置陀螺仪量程 (同步更新换算系数) */
void icm20602_set_gyro_range(icm20602_t *dev, icm20602_gyro_range_t range);

/** @brief 设置加速度量程 (同步更新换算系数) */
void icm20602_set_accel_range(icm20602_t *dev, icm20602_accel_range_t range);

/** @brief 设置陀螺仪/加速度数字低通滤波 */
void icm20602_set_dlpf(icm20602_t *dev, icm20602_gyro_dlpf_t gyro_dlpf,
                       icm20602_accel_dlpf_t accel_dlpf);

/** @brief 设置采样率分频 (0 -> 1kHz, 1 -> 500Hz, 3 -> 250Hz, 9 -> 100Hz) */
void icm20602_set_sample_rate_div(icm20602_t *dev, uint8_t smplrt_div);

/**
  * @brief  读取加速度 + 温度 + 陀螺仪 (14 字节连续读), 结果写入 dev->data
  * @retval ICM20602_OK
  */
uint8_t icm20602_read_all(icm20602_t *dev);

/**
  * @brief  陀螺仪零偏校准 (静止时调用)
  * @param  samples 采样数, 传 0 时默认 500 (1kHz 下约 0.5s)
  */
void icm20602_calibrate_gyro(icm20602_t *dev, uint16_t samples);

/** @brief 设置 Mahony 增益 (two_kp 比例, two_ki 积分; 传 0 用默认值) */
void icm20602_set_gain(icm20602_t *dev, float two_kp, float two_ki);

/** @brief 复位姿态 (四元数归零、清积分项) */
void icm20602_reset_attitude(icm20602_t *dev);

/**
  * @brief  单次解算周期: 读传感器 + Mahony 融合 + 更新欧拉角
  * @param  dt 距上次调用的时间间隔 (s), 定时器 1kHz 填 ICM20602_DEFAULT_DT
  * @note   定时器中断回调内已自动调用, 一般无需手动调用
  */
void icm20602_update(icm20602_t *dev, float dt);

/** @brief 获取欧拉角 (deg), 指针可为 NULL */
void icm20602_get_euler(icm20602_t *dev, float *roll, float *pitch, float *yaw);

/** @brief 获取四元数 (q0..q3) */
void icm20602_get_quaternion(icm20602_t *dev, float q[4]);

/** @brief printf 打印姿态, 建议在主循环调用 (不要在中断里打印) */
void icm20602_print(icm20602_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* __ICM20602_H */
