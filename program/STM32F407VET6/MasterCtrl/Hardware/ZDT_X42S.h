#ifndef __ZDT_X42S_H
#define __ZDT_X42S_H

#ifdef __cplusplus
extern "C" {
#endif

#include "bsp_can.h"
#include <stdbool.h>
#include <stdint.h>

/*==============================================================================
 *  ZDT_X42S.h  —— 张大头 X42S 第二代闭环步进电机（X 固件）CAN 控制库
 *
 *  依据：ZDT_X42S 第二代闭环步进电机用户手册（X 固件）
 *
 *  通讯协议（CAN 扩展帧）：
 *      扩展 ID = (电机地址 << 8) | 分包序号
 *      数据域  = [功能码] + 载荷(含 0x6B 校验)，每包最多 7 字节载荷
 *      超过 7 字节载荷自动分包（本库已自动处理）
 *
 *  方向 Direction：0 = 正转(CW) / 1 = 反转(CCW)
 *  同步 SyncFlag：0 = 立即执行 / 1 = 缓存命令(等待同步触发)
 *
 *  单位（X 固件）：
 *      速度 = 0.1 RPM  （速度值 1000 → 100.0 RPM；范围 0~3000.0 RPM）
 *      角度 = 0.1 °    （角度值 3600 → 360.0°）
 *      加速度 = RPM/S
 *      电流 = mA
 *  可使用下面宏换算。
 *
 *  —— 多机同步控制（本项目重点）——
 *  方式 A（推荐，简单）：对每台电机先发 snF=1 的运动命令缓存，最后广播同步触发
 *      X_Vel_Control(1, X_DIR_CW, 1000, 10000, X_SYNC_FLAG);
 *      X_Vel_Control(2, X_DIR_CW, 1000, 10000, X_SYNC_FLAG);
 *      X_Sync_Motion();                       // 多台同时启动
 *  方式 B（一条报文打包多机命令）：用 X_Build_Frame 生成各机帧，再用 X_Multi_Motor 合并
 *============================================================================*/

/*------------------------------------------------------------------------------
 *  单位换算宏
 *----------------------------------------------------------------------------*/
#define X_RPM_TO_RAW(rpm)        ((uint16_t)((rpm) * 10))         /* RPM -> 0.1RPM   */
#define X_RAW_TO_RPM(raw)        ((float)(raw) / 10.0f)           /* 0.1RPM -> RPM   */
#define X_DEG_TO_RAW(deg)        ((uint32_t)((deg) * 10))         /* 度   -> 0.1°    */
#define X_RAW_TO_DEG(raw)        ((float)(raw) / 10.0f)           /* 0.1° -> 度      */

/* X 固件速度上限（原始值 0.1RPM） */
#define X_SPEED_RAW_MAX          30000U     /* 3000.0 RPM */

/* 多机命令打包缓冲上限（字节） */
#define X_MULTI_MOTOR_MAX        128U

/* 广播地址 */
#define X_BROADCAST_ADDR         0x00U

/*------------------------------------------------------------------------------
 *  枚举
 *----------------------------------------------------------------------------*/
typedef enum { X_DIR_CW = 0, X_DIR_CCW = 1 } X_Dir_t;              /* 运动方向 */
typedef enum { X_SYNC_NOW = 0, X_SYNC_FLAG = 1 } X_Sync_t;         /* 同步标志 */
typedef enum { X_EN_DISABLE = 0, X_EN_ENABLE = 1 } X_EN_t;         /* 使能标志 */
typedef enum { X_STORE_NO = 0, X_STORE_YES = 1 } X_Store_t;        /* 存储标志 */

/* 位置运动模式 */
typedef enum
{
    X_MOVE_REL_LAST    = 0,   /* 相对上一次输入目标位置 */
    X_MOVE_ABSOLUTE    = 1,   /* 相对坐标零点绝对运动   */
    X_MOVE_REL_CURRENT = 2    /* 相对当前实时位置       */
} X_MotionMode_t;

/* 回零模式 */
typedef enum
{
    X_HOME_NEAREST       = 0, /* 单圈就近回零     */
    X_HOME_DIRECTION     = 1, /* 单圈方向回零     */
    X_HOME_COLLISION     = 2, /* 无限位碰撞回零   */
    X_HOME_LIMIT_SWITCH  = 3, /* 限位开关回零     */
    X_HOME_ABS_ZERO      = 4, /* 回到绝对零点     */
    X_HOME_LAST_POWEROFF = 5  /* 回到上次掉电位置 */
} X_HomingMode_t;

/* 读取参数功能码（X 固件） */
typedef enum
{
    X_P_VER          = 0x1F,  /* 固件/硬件版本          */
    X_P_RH           = 0x20,  /* 相电阻/相电感          */
    X_P_PID          = 0x21,  /* PID 参数               */
    X_P_HOME_PARAM   = 0x22,  /* 回零参数               */
    X_P_STIFFNESS    = 0x23,  /* 积分限幅/刚性系数      */
    X_P_VBUS         = 0x24,  /* 总线电压               */
    X_P_IBUS         = 0x26,  /* 总线电流               */
    X_P_CPHA         = 0x27,  /* 相电流                 */
    X_P_ENCODER      = 0x31,  /* 线性化编码器值         */
    X_P_PULSE_COUNT  = 0x32,  /* 输入脉冲数             */
    X_P_TARGET_POS   = 0x33,  /* 电机目标位置           */
    X_P_RT_TARGET    = 0x34,  /* 实时设定目标位置       */
    X_P_VEL          = 0x35,  /* 实时转速               */
    X_P_CPOS         = 0x36,  /* 实时位置               */
    X_P_PERR         = 0x37,  /* 位置误差               */
    X_P_VBAT         = 0x38,  /* 电池电压               */
    X_P_TEMP         = 0x39,  /* 驱动温度               */
    X_P_FLAG         = 0x3A,  /* 电机状态标志           */
    X_P_HOME_FLAG    = 0x3B,  /* 回零状态标志           */
    X_P_HOME_MFLAG   = 0x3C,  /* 回零状态 + 电机状态    */
    X_P_IO           = 0x3D,  /* 引脚 IO 电平            */
    X_P_COLL_ANGLE   = 0x3F,  /* 碰撞回零返回角度       */
    X_P_WINDOW       = 0x41,  /* 位置到达窗口           */
    X_P_CONFIG       = 0x42,  /* 驱动配置参数           */
    X_P_STATE        = 0x43   /* 系统状态参数           */
} X_SysParam_t;

/*------------------------------------------------------------------------------
 *  接口函数
 *----------------------------------------------------------------------------*/

/*---------------- 触发/保护类 ----------------*/
void X_Cal_Encoder(uint8_t addr);          /* 触发编码器校准            */
void X_Restart(uint8_t addr);              /* 重启电机                  */
void X_Zero_Position(uint8_t addr);        /* 将当前位置角度清零        */
void X_Clear_Protection(uint8_t addr);     /* 解除堵转/过热/过流保护    */
void X_Factory_Reset(uint8_t addr);        /* 恢复出厂设置              */

/*---------------- 使能/停止 ----------------*/
void X_En_Control(uint8_t addr, X_EN_t enable, X_Sync_t sync);
void X_Stop_Now(uint8_t addr, X_Sync_t sync);          /* 立即停止 */

/*---------------- 速度模式 (X) ----------------*/
void X_Vel_Control(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s,
                   uint16_t speed_0p1rpm, X_Sync_t sync);
void X_Vel_Limit_Current(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s,
                         uint16_t speed_0p1rpm, X_Sync_t sync, uint16_t current_ma);
void X_Vel(uint8_t addr, int16_t rpm);
/*---------------- 力矩模式 (X) ----------------*/
void X_Torque_Control(uint8_t addr, X_Dir_t dir, uint16_t slope_ma_s,
                      uint16_t current_ma, X_Sync_t sync);
void X_Torque_Limit_Speed(uint8_t addr, X_Dir_t dir, uint16_t slope_ma_s,
                          uint16_t current_ma, X_Sync_t sync, uint16_t max_speed_0p1rpm);

/*---------------- 位置模式 (X) ----------------*/
void X_Pos_Direct(uint8_t addr, X_Dir_t dir, uint16_t speed_0p1rpm,
                  uint32_t angle_0p1deg, X_MotionMode_t mode, X_Sync_t sync);
void X_Pos_Direct_Limit(uint8_t addr, X_Dir_t dir, uint16_t speed_0p1rpm,
                        uint32_t angle_0p1deg, X_MotionMode_t mode, X_Sync_t sync,
                        uint16_t current_ma);
void X_Pos_Trap(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s, uint16_t decel_rpm_s,
                uint16_t max_speed_0p1rpm, uint32_t angle_0p1deg, X_MotionMode_t mode,
                X_Sync_t sync);
void X_Pos_Trap_Limit(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s, uint16_t decel_rpm_s,
                      uint16_t max_speed_0p1rpm, uint32_t angle_0p1deg, X_MotionMode_t mode,
                      X_Sync_t sync, uint16_t current_ma);

/*---------------- 快速位置模式 (X, V2.0.0+) ----------------*/
void X_Fast_Pos_Cfg(uint8_t addr, uint16_t accel_rpm_s, uint16_t decel_rpm_s,
                    uint16_t max_speed_0p1rpm, X_MotionMode_t mode, X_Sync_t sync,
                    uint16_t max_current_ma);
void X_Fast_Pos_Angle(uint8_t addr, int32_t angle_0p1deg);   /* 有符号 0.1° */

/*---------------- 多机同步 ----------------*/
void X_Sync_Motion(void);                          /* 广播 0xFF 触发同步运动 */
void X_Multi_Motor(const uint8_t *frames, uint16_t len);  /* 0xAA 打包多机命令 */

/**
 * @brief  构建一条含 0x6B 校验的完整逻辑帧（用于 X_Multi_Motor 的子帧）
 * @param  addr     电机地址
 * @param  code     功能码
 * @param  body     参数体（不含功能码与校验）
 * @param  body_len 参数体长度
 * @param  out      输出缓冲（需 >= body_len + 3）
 * @retval 生成的帧长度（= body_len + 3）
 */
uint16_t X_Build_Frame(uint8_t addr, uint8_t code, const uint8_t *body,
                       uint8_t body_len, uint8_t *out);

/*---------------- 读取参数 ----------------*/
void X_Read_Sys_Param(uint8_t addr, X_SysParam_t param);

/*---------------- 非阻塞位置采集（1kHz 定时器驱动） ----------------*/
void  X_Async_Init(uint8_t addr);       /* 设定被采集的电机地址（启动定时器前调用） */
void  X_Async_1kHz(void);               /* 放到 1kHz 定时器中断中调用，内部不阻塞 */
float X_Get_Position_Deg(void);         /* 最新位置，单位度，随时可读 */
bool  X_Position_Valid(void);           /* true = 已收到过有效应答 */

/*---------------- 回零 ----------------*/
void X_Home_Set_Zero(uint8_t addr, X_Store_t store);          /* 设置回零零点位置 */
void X_Home_Modify_Params(uint8_t addr, X_Store_t store, X_HomingMode_t mode, X_Dir_t dir,
                          uint16_t speed_rpm, uint32_t timeout_ms, uint16_t collision_speed_rpm,
                          uint16_t collision_current_ma, uint16_t collision_time_ms, bool auto_home);
void X_Home_Trigger(uint8_t addr, X_HomingMode_t mode, X_Sync_t sync);
void X_Home_Stop(uint8_t addr);                               /* 中断并退出回零 */

#ifdef __cplusplus
}
#endif

#endif /* __ZDT_X42S_H */
