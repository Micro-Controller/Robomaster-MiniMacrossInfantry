#include "ZDT_X42S.h"
#include <math.h>
/*==============================================================================
 *  ZDT_X42S.c  —— 张大头 X42S 第二代闭环步进电机（X 固件）CAN 控制库实现
 *
 *  逻辑帧格式：
 *      [地址][功能码][参数...][0x6B 校验]
 *  CAN 分包（扩展帧）：
 *      ExtId = (地址 << 8) | 分包序号
 *      Data  = [功能码] + 载荷(含校验, 每包最多 7 字节)
 *============================================================================*/

/* 固定校验码 */
#define X_CHECK                     0x6BU

/* 多机打包缓冲 */
static uint8_t s_multi_buf[X_MULTI_MOTOR_MAX];

/**
 * @brief  将整条逻辑帧按 X 固件协议分包并发送
 * @param  cmd 逻辑帧缓冲（cmd[0]=地址，末字节为 0x6B 校验）
 * @param  len 逻辑帧总长度（含地址与校验）
 */
static void X_SendCmd(const uint8_t *cmd, uint16_t len)
{
    CAN_MsgTypeDef tx;
    uint16_t i = 0U, j, k, l;
    uint8_t packNum = 0U;

    if (len < 3U)
    {
        return;
    }

    j = (uint16_t)(len - 2U);   /* 地址与功能码之后、需发送的全部字节（含校验） */

    while (i < j)
    {
        k = (uint16_t)(j - i);

        tx.IDE   = CAN_ID_EXT;
        tx.RTR   = CAN_RTR_DATA;
        tx.StdId = 0U;
        tx.ExtId = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;   /* 高8位地址, 低8位分包号 */
        tx.Data[0] = cmd[1];                                      /* 功能码 */

        if (k < 8U)
        {
            for (l = 0U; l < k; l++, i++)
            {
                tx.Data[l + 1U] = cmd[i + 2U];
            }
            tx.DLC = (uint8_t)(k + 1U);
        }
        else
        {
            for (l = 0U; l < 7U; l++, i++)
            {
                tx.Data[l + 1U] = cmd[i + 2U];
            }
            tx.DLC = 8U;
        }

        can_SendMsg(&tx);
        packNum++;
    }
}

/* 大端写入辅助 */
static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

/*==============================================================================
 *  触发/保护类
 *============================================================================*/

void X_Cal_Encoder(uint8_t addr)
{
    uint8_t c[4] = { addr, 0x06, 0x45, X_CHECK };
    X_SendCmd(c, 4);
}

void X_Restart(uint8_t addr)
{
    uint8_t c[4] = { addr, 0x08, 0x97, X_CHECK };
    X_SendCmd(c, 4);
}

void X_Zero_Position(uint8_t addr)
{
    uint8_t c[4] = { addr, 0x0A, 0x6D, X_CHECK };
    X_SendCmd(c, 4);
}

void X_Clear_Protection(uint8_t addr)
{
    uint8_t c[4] = { addr, 0x0E, 0x52, X_CHECK };
    X_SendCmd(c, 4);
}

void X_Factory_Reset(uint8_t addr)
{
    uint8_t c[4] = { addr, 0x0F, 0x5F, X_CHECK };
    X_SendCmd(c, 4);
}

/*==============================================================================
 *  使能 / 停止
 *============================================================================*/

void X_En_Control(uint8_t addr, X_EN_t enable, X_Sync_t sync)
{
    uint8_t c[6];
    c[0] = addr;
    c[1] = 0xF3;
    c[2] = 0xAB;
    c[3] = (uint8_t)enable;
    c[4] = (uint8_t)sync;
    c[5] = X_CHECK;
    X_SendCmd(c, 6);
}

void X_Stop_Now(uint8_t addr, X_Sync_t sync)
{
    uint8_t c[5];
    c[0] = addr;
    c[1] = 0xFE;
    c[2] = 0x98;
    c[3] = (uint8_t)sync;
    c[4] = X_CHECK;
    X_SendCmd(c, 5);
}

/*==============================================================================
 *  速度模式（X）
 *============================================================================*/

void X_Vel_Control(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s,
                   uint16_t speed_0p1rpm, X_Sync_t sync)
{
    uint8_t c[9];
    c[0] = addr;
    c[1] = 0xF6;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], accel_rpm_s);
    put_u16(&c[5], speed_0p1rpm);
    c[7] = (uint8_t)sync;
    c[8] = X_CHECK;
    X_SendCmd(c, 9);
}

void X_Vel_Limit_Current(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s,
                         uint16_t speed_0p1rpm, X_Sync_t sync, uint16_t current_ma)
{
    uint8_t c[11];
    c[0] = addr;
    c[1] = 0xC6;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], accel_rpm_s);
    put_u16(&c[5], speed_0p1rpm);
    c[7] = (uint8_t)sync;
    put_u16(&c[8], current_ma);
    c[10] = X_CHECK;
    X_SendCmd(c, 11);
}

void X_Vel(uint8_t addr, int16_t rpm)
{
    if(rpm < 0)
    {
        rpm = -rpm;
        X_Vel_Control(addr, X_DIR_CW, 60000U, X_RPM_TO_RAW(rpm), X_SYNC_NOW);
    }else{
        X_Vel_Control(addr, X_DIR_CCW, 60000U, X_RPM_TO_RAW(rpm), X_SYNC_NOW);
    }
}

/*==============================================================================
 *  力矩模式（X）
 *============================================================================*/

void X_Torque_Control(uint8_t addr, X_Dir_t dir, uint16_t slope_ma_s,
                      uint16_t current_ma, X_Sync_t sync)
{
    uint8_t c[9];
    c[0] = addr;
    c[1] = 0xF5;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], slope_ma_s);
    put_u16(&c[5], current_ma);
    c[7] = (uint8_t)sync;
    c[8] = X_CHECK;
    X_SendCmd(c, 9);
}

void X_Torque_Limit_Speed(uint8_t addr, X_Dir_t dir, uint16_t slope_ma_s,
                          uint16_t current_ma, X_Sync_t sync, uint16_t max_speed_0p1rpm)
{
    uint8_t c[11];
    c[0] = addr;
    c[1] = 0xC5;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], slope_ma_s);
    put_u16(&c[5], current_ma);
    c[7] = (uint8_t)sync;
    put_u16(&c[8], max_speed_0p1rpm);
    c[10] = X_CHECK;
    X_SendCmd(c, 11);
}

/*==============================================================================
 *  位置模式（X）
 *============================================================================*/

void X_Pos_Direct(uint8_t addr, X_Dir_t dir, uint16_t speed_0p1rpm,
                  uint32_t angle_0p1deg, X_MotionMode_t mode, X_Sync_t sync)
{
    uint8_t c[12];
    c[0] = addr;
    c[1] = 0xFB;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], speed_0p1rpm);
    put_u32(&c[5], angle_0p1deg);
    c[9]  = (uint8_t)mode;
    c[10] = (uint8_t)sync;
    c[11] = X_CHECK;
    X_SendCmd(c, 12);
}

void X_Pos_Direct_Limit(uint8_t addr, X_Dir_t dir, uint16_t speed_0p1rpm,
                        uint32_t angle_0p1deg, X_MotionMode_t mode, X_Sync_t sync,
                        uint16_t current_ma)
{
    uint8_t c[14];
    c[0] = addr;
    c[1] = 0xCB;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], speed_0p1rpm);
    put_u32(&c[5], angle_0p1deg);
    c[9]  = (uint8_t)mode;
    c[10] = (uint8_t)sync;
    put_u16(&c[11], current_ma);
    c[13] = X_CHECK;
    X_SendCmd(c, 14);
}

void X_Pos_Trap(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s, uint16_t decel_rpm_s,
                uint16_t max_speed_0p1rpm, uint32_t angle_0p1deg, X_MotionMode_t mode,
                X_Sync_t sync)
{
    uint8_t c[16];
    c[0] = addr;
    c[1] = 0xFD;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], accel_rpm_s);
    put_u16(&c[5], decel_rpm_s);
    put_u16(&c[7], max_speed_0p1rpm);
    put_u32(&c[9], angle_0p1deg);
    c[13] = (uint8_t)mode;
    c[14] = (uint8_t)sync;
    c[15] = X_CHECK;
    X_SendCmd(c, 16);
}

void X_Pos_Trap_Limit(uint8_t addr, X_Dir_t dir, uint16_t accel_rpm_s, uint16_t decel_rpm_s,
                      uint16_t max_speed_0p1rpm, uint32_t angle_0p1deg, X_MotionMode_t mode,
                      X_Sync_t sync, uint16_t current_ma)
{
    uint8_t c[18];
    c[0] = addr;
    c[1] = 0xCD;
    c[2] = (uint8_t)dir;
    put_u16(&c[3], accel_rpm_s);
    put_u16(&c[5], decel_rpm_s);
    put_u16(&c[7], max_speed_0p1rpm);
    put_u32(&c[9], angle_0p1deg);
    c[13] = (uint8_t)mode;
    c[14] = (uint8_t)sync;
    put_u16(&c[15], current_ma);
    c[17] = X_CHECK;
    X_SendCmd(c, 18);
}

/*==============================================================================
 *  快速位置模式（X, V2.0.0+）
 *============================================================================*/

void X_Fast_Pos_Cfg(uint8_t addr, uint16_t accel_rpm_s, uint16_t decel_rpm_s,
                    uint16_t max_speed_0p1rpm, X_MotionMode_t mode, X_Sync_t sync,
                    uint16_t max_current_ma)
{
    uint8_t c[13];
    c[0] = addr;
    c[1] = 0xF1;
    put_u16(&c[2], accel_rpm_s);
    put_u16(&c[4], decel_rpm_s);
    put_u16(&c[6], max_speed_0p1rpm);
    c[8]  = (uint8_t)mode;
    c[9]  = (uint8_t)sync;
    put_u16(&c[10], max_current_ma);
    c[12] = X_CHECK;
    X_SendCmd(c, 13);
}

void X_Fast_Pos_Angle(uint8_t addr, int32_t angle_0p1deg)
{
    uint8_t c[7];
    c[0] = addr;
    c[1] = 0xFC;
    put_u32(&c[2], (uint32_t)angle_0p1deg);   /* 有符号 int32，大端 */
    c[6] = X_CHECK;
    X_SendCmd(c, 7);
}

/*==============================================================================
 *  多机同步
 *============================================================================*/

void X_Sync_Motion(void)
{
    uint8_t c[4];
    c[0] = X_BROADCAST_ADDR;   /* 广播地址触发同步 */
    c[1] = 0xFF;
    c[2] = 0x66;
    c[3] = X_CHECK;
    X_SendCmd(c, 4);
}

uint16_t X_Build_Frame(uint8_t addr, uint8_t code, const uint8_t *body,
                       uint8_t body_len, uint8_t *out)
{
    uint16_t i;
    if (out == NULL)
    {
        return 0U;
    }
    out[0] = addr;
    out[1] = code;
    for (i = 0U; i < body_len; i++)
    {
        out[2U + i] = body[i];
    }
    out[2U + body_len] = X_CHECK;
    return (uint16_t)(body_len + 3U);
}

/**
  * @brief  多机命令（功能码 0xAA）：把多台电机的完整命令帧合并成一条命令一次发出
  * @param  frames 多台电机完整帧的拼接缓冲（每帧以 0x6B 结尾）
  * @param  len    frames 总长度
  */
void X_Multi_Motor(const uint8_t *frames, uint16_t len)
{
    uint16_t total;

    if ((frames == NULL) || (len == 0U))
    {
        return;
    }

    total = (uint16_t)(5U + len);          /* 地址+功能码+长度(2)+校验 = 5 */
    if (total > X_MULTI_MOTOR_MAX)
    {
        return;
    }

    s_multi_buf[0] = X_BROADCAST_ADDR;     /* 多机命令固定广播地址 0 */
    s_multi_buf[1] = 0xAA;                 /* 功能码 */
    s_multi_buf[2] = (uint8_t)(total >> 8);
    s_multi_buf[3] = (uint8_t)(total & 0xFF);
    {
        uint16_t i;
        for (i = 0U; i < len; i++)
        {
            s_multi_buf[4U + i] = frames[i];
        }
    }
    s_multi_buf[4U + len] = X_CHECK;

    X_SendCmd(s_multi_buf, total);
}

/*==============================================================================
 *  读取参数
 *============================================================================*/

void X_Read_Sys_Param(uint8_t addr, X_SysParam_t param)
{
    uint8_t c[5];
    uint8_t i = 0U;

    c[i] = addr; ++i;

    if (param == X_P_CONFIG)
    {
        c[i] = 0x42; ++i;
        c[i] = 0x6C; ++i;
    }
    else if (param == X_P_STATE)
    {
        c[i] = 0x43; ++i;
        c[i] = 0x7A; ++i;
    }
    else
    {
        c[i] = (uint8_t)param; ++i;
    }

    c[i] = X_CHECK; ++i;
    X_SendCmd(c, i);
}

/*==============================================================================
 *  非阻塞位置采集（由 1kHz 定时器中断驱动）
 *============================================================================*/

#define X_ASYNC_QUERY_DIV      10U      /* 1kHz 下每 10 拍查询一次 → 100Hz */

static uint8_t        s_asyncAddr  = 0U;
static uint32_t       s_asyncTick  = 0U;
static volatile float s_asyncPos   = 0.0f;
static volatile bool  s_asyncValid = false;

void X_Async_Init(uint8_t addr)
{
    if (addr == X_BROADCAST_ADDR)
    {
        return;
    }

    s_asyncAddr  = addr;
    s_asyncTick  = 0U;
    s_asyncPos   = 0.0f;
    s_asyncValid = false;
}

void X_Async_1kHz(void)
{
    CAN_MsgTypeDef rx;
    int32_t raw;

    s_asyncTick++;

    if (((s_asyncTick % X_ASYNC_QUERY_DIV) == 0U) && (s_asyncAddr != X_BROADCAST_ADDR))
    {
        X_Read_Sys_Param(s_asyncAddr, X_P_CPOS);      /* 只发查询，不等应答 */
    }

    /* 取走队列中的应答帧；can_ReceiveMsg 内部有临界区保护 */
    while (can_ReceiveMsg(&rx))
    {
        if ((rx.IDE != CAN_ID_EXT) ||
            (((rx.ExtId >> 8) & 0xFFU) != s_asyncAddr) ||
            (rx.DLC < 6U) ||
            (rx.Data[0] != 0x36U))
        {
            continue;                                 /* 不是本机位置应答 */
        }

        if (rx.DLC >= 7U)                              /* 符号字节 + 4 字节大端 */
        {
            raw = ((int32_t)rx.Data[2] << 24) |
                  ((int32_t)rx.Data[3] << 16) |
                  ((int32_t)rx.Data[4] << 8)  |
                   (int32_t)rx.Data[5];
            if (rx.Data[1] != 0U)
            {
                raw = -raw;
            }
        }
        else                                          /* 4 字节有符号大端 */
        {
            raw = ((int32_t)rx.Data[1] << 24) |
                  ((int32_t)rx.Data[2] << 16) |
                  ((int32_t)rx.Data[3] << 8)  |
                   (int32_t)rx.Data[4];
        }

        s_asyncPos   = -fmodf((float)raw / 10.0f / 30.0f + 180.0f, 360.0f);;            /* 0.1° → 度 */
        if(s_asyncPos < 0) s_asyncPos += 360.0f;
        s_asyncValid = true;
    }
}

float X_Get_Position_Deg(void)
{
    return s_asyncPos;
}

bool X_Position_Valid(void)
{
    return s_asyncValid;
}

/*==============================================================================
 *  回零
 *============================================================================*/

void X_Home_Set_Zero(uint8_t addr, X_Store_t store)
{
    uint8_t c[5];
    c[0] = addr;
    c[1] = 0x93;
    c[2] = 0x88;
    c[3] = (uint8_t)store;
    c[4] = X_CHECK;
    X_SendCmd(c, 5);
}

void X_Home_Modify_Params(uint8_t addr, X_Store_t store, X_HomingMode_t mode, X_Dir_t dir,
                          uint16_t speed_rpm, uint32_t timeout_ms, uint16_t collision_speed_rpm,
                          uint16_t collision_current_ma, uint16_t collision_time_ms, bool auto_home)
{
    uint8_t c[20];
    c[0] = addr;
    c[1] = 0x4C;
    c[2] = 0xAE;
    c[3] = (uint8_t)store;
    c[4] = (uint8_t)mode;
    c[5] = (uint8_t)dir;
    put_u16(&c[6], speed_rpm);
    put_u32(&c[8], timeout_ms);
    put_u16(&c[12], collision_speed_rpm);
    put_u16(&c[14], collision_current_ma);
    put_u16(&c[16], collision_time_ms);
    c[18] = auto_home ? 1U : 0U;
    c[19] = X_CHECK;
    X_SendCmd(c, 20);
}

void X_Home_Trigger(uint8_t addr, X_HomingMode_t mode, X_Sync_t sync)
{
    uint8_t c[5];
    c[0] = addr;
    c[1] = 0x9A;
    c[2] = (uint8_t)mode;
    c[3] = (uint8_t)sync;
    c[4] = X_CHECK;
    X_SendCmd(c, 5);
}

void X_Home_Stop(uint8_t addr)
{
    uint8_t c[4];
    c[0] = addr;
    c[1] = 0x9C;
    c[2] = 0x48;
    c[3] = X_CHECK;
    X_SendCmd(c, 4);
}
