/**
 * @file    crsf.h
 * @brief   CRSF (TBS Crossfire) 协议解析库（STM32F407VET6 / HAL库 / CubeMX）
 * @author  生成于 TRAE
 *
 * 设计要点（自动刷新版）：
 *  - RX：DMA + 串口 IDLE 空闲中断
 *  - 帧解析在中断里完成：每收到一帧立即解出通道值写入 h->rx.channel[]
 *  - 失联检测：在 SysTick_Handler 里调 CRSF_OnTick(&hcrsf)，超时自动钳通道至中位 + 置 failsafe
 *  - 主程序可随时直接读 hcrsf.rx.channel[] / hcrsf.rx.failsafe，无需调用任何刷新函数
 *
 * 依赖（CubeMX 中需完成）：
 *  1. 选定一个 USART/UART（例如 USART3），波特率 420000，8N1
 *  2. 使能该 USART 的 RX DMA（Normal 模式，优先级默认）
 *  3. 在 NVIC 中使能该 USART 全局中断 与 对应 DMA 通道中断
 *  4. 在生成的 USARTx_IRQHandler 中调用 CRSF_OnUartIrq()
 *
 * 调用流程：
 *    CRSF_Init(&hcrsf, &huart3);    // 初始化后自动接管 SysTick 失联检测
 *    while (1) {
 *        // 直接读结构体即可，全是最新值
 *        if (!hcrsf.rx.failsafe) {
 *            uint16_t ch1 = hcrsf.rx.channel[0];
 *            ...
 *        }
 *    }
 *
 * 注意：
 *  - 库默认会重定义 HAL_SYSTICK_Callback 弱函数，自动每 1ms 跑失联检测。
 *    若你自己也要用 HAL_SYSTICK_Callback，请改用自己的 TIM6 周期调用 CRSF_OnTick()。
 *  - 跑 FreeRTOS 时 SysTick 被 RTOS 占用，必须改用 TIM6 调 CRSF_OnTick()。
 */

#ifndef CRSF_H
#define CRSF_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ===================== 调试计数器（可选，main.c 里可直接 extern 引用）===================== */
extern volatile uint32_t g_crsf_idle_cnt;     /* IDLE 中断次数 */
extern volatile uint32_t g_crsf_parse_ok;    /* 解析成功次数 */
extern volatile uint32_t g_crsf_parse_fail;  /* 解析失败次数 */

/* ===================== 协议常量 ===================== */
#define CRSF_BAUDRATE              420000U     /* CRSF 标称波特率 */
#define CRSF_SYNC_BYTE             0xC8U       /* 帧首字节（device address）*/
#define CRSF_MAX_PAYLOAD_LEN       64U         /* 单帧 payload 最大长度 */
#define CRSF_FRAME_MAX_LEN         (CRSF_MAX_PAYLOAD_LEN + 4) /* addr+len+type+payload+crc */

#define CRSF_MAX_CHANNELS          16U          /* 最多 16 通道 */
#define CRSF_CH_VALUE_MIN          172U         /* 11 位最小值 */
#define CRSF_CH_VALUE_MAX          1811U        /* 11 位最大值 */
#define CRSF_CH_VALUE_CENTER       992U         /* 中位 */

#define CRSF_DEFAULT_TIMEOUT_MS    250U         /* 失联超时阈值 */

/* CRSF frame type 字段 */
#define CRSF_FRAME_TYPE_GPS        0x02U
#define CRSF_FRAME_TYPE_VARIOSPEED 0x10U
#define CRSF_FRAME_TYPE_BATTERY    0x08U
#define CRSF_FRAME_TYPE_CHANNELS   0x16U
#define CRSF_FRAME_TYPE_ATTITUDE   0x1DU
#define CRSF_FRAME_TYPE_CUSTOM     0x21U

/* CRSF 帧的设备地址 */
#define CRSF_ADDRESS_FLIGHT_CTRL   0xC8U
#define CRSF_ADDRESS_RADIO        0xEAU
#define CRSF_ADDRESS_RECEIVER     0xECU

/* ===================== 数据结构 ===================== */
typedef enum {
    CRSF_OK            = 0,
    CRSF_ERR_ARGS      = -1,
    CRSF_ERR_BUSY      = -2,
    CRSF_ERR_CRC       = -3,
    CRSF_ERR_NO_FRAME  = -4,
    CRSF_ERR_TOO_LONG  = -5,
} CRSF_Status_t;

/* 遥测 Battery 帧数据 */
typedef struct {
    float    voltage;            /* V，例如 11.1 */
    float    current;            /* A，可正可负 */
    int8_t   capacity_remaining; /* % 0~100 */
} CRSF_Battery_t;

/* 遥测 Attitude 帧数据（度） */
typedef struct {
    float roll;
    float pitch;
    float yaw;
} CRSF_Attitude_t;

/**
 * RX 状态结构。
 * 主程序直接读 channel[] 和 failsafe 即可，无需调用任何刷新函数。
 */
typedef struct {
    uint16_t channel[CRSF_MAX_CHANNELS]; /* 原始 11 位值 (172~1811)，failsafe 时被钳至中位 */
    bool     failsafe;                   /* true 表示已超时失联，自动维护 */
    uint32_t last_rx_tick;               /* 最近一帧有效帧对应的 HAL_GetTick() */
    volatile bool new_frame;              /* 收到新帧置位；用户可读后写 false 清除 */
} CRSF_Rx_t;

typedef struct {
    UART_HandleTypeDef *huart;          /* 由 CRSF_Init 注入 */
    uint8_t  rx_buf[CRSF_FRAME_MAX_LEN];/* DMA 接收缓冲 */
    uint16_t rx_len;                    /* 本次 DMA 收到的字节数 */
    uint8_t  tx_buf[CRSF_FRAME_MAX_LEN];/* 发送缓冲 */
    uint32_t timeout_ms;                /* 失联阈值，可在 Init 后修改 */
    CRSF_Rx_t rx;
} CRSF_Handle_t;

/* ===================== 公共 API ===================== */

/**
 * @brief   初始化 CRSF 库
 * @param   h      库句柄（用户定义全局变量）
 * @param   huart  CubeMX 生成的 UART 句柄（&huart1 / &huart2 / &huart3 / &uart4 ...）
 * @return  CRSF_OK / CRSF_ERR_ARGS / CRSF_ERR_BUSY
 * @note    CubeMX 中需先配置该串口为 420000 8N1，并使能 RX-DMA + 全局中断
 *          失联检测需在 SysTick_Handler 里调用 CRSF_OnTick(&hcrsf)
 */
CRSF_Status_t CRSF_Init(CRSF_Handle_t *h, UART_HandleTypeDef *huart);

/**
 * @brief   在 USARTx_IRQHandler 中调用，处理 IDLE 空闲中断
 * @note    内部完成：DMA 计数 → 帧解析 → 通道更新 → 失联标志清零 → 重启 DMA
 *          必须由用户在 stm32f4xx_it.c 的对应 IRQ handler 中调用
 */
void CRSF_OnUartIrq(CRSF_Handle_t *h);

/**
 * @brief   周期性失联检测（建议 1ms 一次）
 * @note    必须由用户在 stm32f4xx_it.c 的 SysTick_Handler 里调用：
 *          CRSF_OnTick(&hcrsf);
 *          FreeRTOS 下 SysTick 被占用，请在 TIM6 等 1ms 周期中断里调用
 */
void CRSF_OnTick(CRSF_Handle_t *h);

/* ===================== 遥测发送 API ===================== */

CRSF_Status_t CRSF_SendBattery(CRSF_Handle_t *h, const CRSF_Battery_t *b);
CRSF_Status_t CRSF_SendAttitude(CRSF_Handle_t *h, const CRSF_Attitude_t *a);
CRSF_Status_t CRSF_SendCustom(CRSF_Handle_t *h, uint8_t type, const uint8_t *payload, uint8_t len);

#endif /* CRSF_H */
