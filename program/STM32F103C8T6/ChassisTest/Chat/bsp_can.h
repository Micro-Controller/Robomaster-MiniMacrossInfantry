#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/*==============================================================================
 *  bsp_can.h  —— STM32F103C8T6 (CubeMX HAL) CAN 驱动 + 板间通讯应用层
 *
 *  本文件可完全独立使用，不依赖任何其他自定义模块。
 *  F103 <-> F407 使用同一套应用层协议（本文件与 BSP/bsp_can.h 一致）。
 *
 *  目标平台：STM32F103C8T6（SYSCLK 72MHz，APB1 36MHz）
 *  通讯速率：500 kbps
 *  引脚    ：PB8 = CAN1_RX，PB9 = CAN1_TX（需 AFIO 重映射）
 *  中断向量：USB_LP_CAN1_RX0_IRQn
 *
 *  （F103 只有一个 CAN 实例，CubeMX 生成的句柄名为 hcan；
 *    若你的工程里叫 hcan1，改下面 CANx_HANDLE 一行即可。）
 *============================================================================*/

/*------------------------------------------------------------------------------
 *  用户配置区（驱动层）
 *----------------------------------------------------------------------------*/

#define CANx                     CAN1
#define CANx_HANDLE              hcan                 /* CubeMX(F103) 句柄名 */
#define CAN_RX_IRQn              USB_LP_CAN1_RX0_IRQn
#define CAN_RX_IRQHandler        USB_LP_CAN1_RX0_IRQHandler

#define CAN_GPIO_PORT            GPIOB
#define CAN_GPIO_CLK_ENABLE()    __HAL_RCC_GPIOB_CLK_ENABLE()
#define CAN_RX_PIN               GPIO_PIN_8
#define CAN_TX_PIN               GPIO_PIN_9
#define CAN_REMAP_CONFIG()       do { __HAL_RCC_AFIO_CLK_ENABLE(); __HAL_AFIO_REMAP_CAN1_2(); } while (0U)

/* 波特率 = APB1 / Prescaler / (1 + BS1 + BS2) = 36MHz/6/(1+8+3) = 500kbps */
#define CAN_PRESCALER            6U
#define CAN_SJW                  CAN_SJW_1TQ
#define CAN_BS1                  CAN_BS1_8TQ
#define CAN_BS2                  CAN_BS2_3TQ

#define CAN_RX_QUEUE_LEN         16U

/*   0 = 本库定义句柄并完成全部初始化
 *   1 = 使用 CubeMX 生成的 hcan（已在 Core/Src/can.c 定义） */
#define CAN1_HANDLE_ALREADY_DEFINED   1

/*   1 = 本库提供中断入口 ；0 = 用 stm32f1xx_it.c 里 CubeMX 生成的 */
#define CAN_USE_BUILTIN_IRQ      0

/*------------------------------------------------------------------------------
 *  驱动层数据类型
 *----------------------------------------------------------------------------*/

/* ChassisCtrl 共 6 字节，天然无填充，packed 是保险 */
typedef struct __attribute__((packed))
{
    int16_t x;
    int16_t y;
    int16_t yaw;
} ChassisCtrl;

#define APP_TYPE_CHASSIS   0x10U    /* 结构体类型码，接收端靠它区分 */
#define NODE_F103          3U       /* F103 的节点地址 */

typedef struct
{
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint8_t  DLC;
    uint8_t  Data[8];
} CAN_MsgTypeDef;

typedef struct
{
    CAN_MsgTypeDef CAN_RxMsg;
    CAN_MsgTypeDef CAN_TxMsg;
    volatile bool  rxFrameFlag;
} CAN_t;

extern CAN_HandleTypeDef CANx_HANDLE;
extern CAN_t can;

/*------------------------------------------------------------------------------
 *  驱动层接口
 *----------------------------------------------------------------------------*/

bool     can_init(void);
bool     can_SendMsg(const CAN_MsgTypeDef *msg);
bool     can_SendStd(uint16_t stdId, const uint8_t *data, uint8_t len);
bool     can_SendExt(uint32_t extId, const uint8_t *data, uint8_t len);
bool     can_ReceiveMsg(CAN_MsgTypeDef *msg);
uint16_t can_Available(void);
void     can_ResetRx(void);

/*==============================================================================
 *  应用层协议（板间通讯）—— F103 与 F407 必须完全一致
 *
 *  扩展帧 ID 布局（29 位，实际只用低 26 位）：
 *      bit28     : TAG   板间协议标识，恒为 1（电机报文此位恒为 0）
 *      bit27     : FRAG  1 = 结构体分片帧，0 = 普通消息
 *      bit23..16 : CMD   功能码 / 结构体类型（1 ~ 255）
 *      bit15..8  : DST   目标地址（0 = 广播）
 *      bit7..0   : SRC   源地址
 *
 *  F103 用硬件验收过滤器（见 bsp_can.c 的 can_filter_init）只放行
 *  「TAG=1 且 DST=本机或广播」的帧，电机与其它节点的报文不进接收 FIFO。
 *
 *  普通消息：Data[0..7] 直接是载荷，最多 8 字节
 *  分片帧  ：Data[0] = 分片序号(0~N-1)，Data[1] = 总片数 N，
 *            Data[2..7] = 6 字节载荷
 *            单个结构体最大 = 6 * 255 = 1530 字节
 *============================================================================*/

#define CAN_APP_BROADCAST        0x00U   /* 广播地址                    */
#define CAN_APP_DATA_MAX         8U      /* 普通消息单帧最大载荷        */
#define CAN_APP_FRAG_PAYLOAD     6U      /* 分片帧每片载荷字节数        */
#define CAN_FRAG_BUF_SIZE        256U    /* 结构体重组缓冲（≥ 最大结构体）*/

/* 解析后的普通应用层消息 */
typedef struct
{
    uint8_t src;                          /* 源地址                      */
    uint8_t dst;                          /* 目标地址                    */
    uint8_t cmd;                          /* 功能码                      */
    uint8_t len;                          /* data 有效字节数 0 ~ 8       */
    uint8_t data[CAN_APP_DATA_MAX];
} CanAppFrame_t;

void    Can_SetNodeAddr(uint8_t addr);    /* 本机节点地址 1 ~ 255        */
uint8_t Can_GetNodeAddr(void);

/* 普通消息（≤ 8 字节） */
bool Can_SendTo(uint8_t dst, uint8_t cmd, const uint8_t *data, uint8_t len);
bool Can_SendBroadcast(uint8_t cmd, const uint8_t *data, uint8_t len);

/* 取出一条普通消息（自动丢弃非本机非广播帧） */
bool Can_Poll(CanAppFrame_t *frame);

/**
 * @brief  发送任意结构体（自动分片），两端 struct 定义须一致
 * @param  dst  目标地址（CAN_APP_BROADCAST 为广播）
 * @param  type 结构体类型标识 1 ~ 255（接收端据此区分）
 * @param  data 结构体指针
 * @param  len  sizeof(结构体)
 * @retval true 全部发出，false 中途失败或超长
 */
bool Can_SendStruct(uint8_t dst, uint8_t type, const void *data, uint16_t len);

/**
 * @brief  取出一个已自动重组完成的结构体
 * @param  type   输出结构体类型（可传 NULL）
 * @param  src    输出源节点地址（可传 NULL）
 * @param  out    输出缓冲区（结构体变量地址）
 * @param  outCap 缓冲区容量，应传 sizeof(结构体)
 * @param  outLen 输出实际字节数（可传 NULL）
 * @retval true 取到完整结构体，false 尚无完整结构体
 */
bool Can_RecvStruct(uint8_t *type, uint8_t *src, void *out, uint16_t outCap, uint16_t *outLen);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_CAN_H */
