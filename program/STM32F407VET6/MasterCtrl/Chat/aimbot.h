#ifndef __AIMBOT_H
#define __AIMBOT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/*==============================================================================
 *  aimbot.h —— USART3 + DMA 接收目标角度
 *
 *  数据格式（一行一帧，\r\n 结束）：
 *      <yaw>,<pitch>            例： -3.40,8.70
 *      字段顺序固定为「先 yaw 后 pitch」；尖括号可写可不写
 *
 *  单位：内部按 0.01° 存储（-3.40° -> -340），有效范围 ±327.67°
 *
 *  工作方式：DMA 循环接收 + 空闲中断，全程在中断里完成解析，
 *            主循环不需要轮询，随时读取 abctrl 即可拿到最新值。
 *============================================================================*/

typedef struct
{
    int16_t pitch;   /* 目标俯仰角，单位 0.01° */
    int16_t yaw;     /* 目标偏航角，单位 0.01° */
} AimbotCtrl;

extern volatile bool abctrl_updated;       /* 成功解析一帧后置 true，可由用户清零 */
extern volatile uint32_t abctrl_rx_count;  /* 累计成功帧数，用于判断链路是否有数据 */

/**
 * @brief  启动 USART3 的 DMA 循环接收
 * @note   必须在 MX_DMA_Init() 与 MX_USART3_UART_Init() 之后调用
 * @param  ctrl 指向主程序中的 AimbotCtrl 变量，模块收到数据后直接写入其中，
 *              主程序随时读该变量即为最新值，无需调用任何读取接口
 * @retval true = 启动成功；false = 参数为空或 DMA/串口未配置好
 */
bool Aimbot_Init(AimbotCtrl *ctrl);

/**
 * @brief  USART3 接收事件处理（DMA 完成 / 空闲中断）
 * @note   如果工程的 HAL_UARTEx_RxEventCallback 定义在主程序里，
 *         请在该回调内调用本函数，本模块不再自行定义全局回调
 * @param  huart 串口句柄（非 USART3 会被自动忽略）
 * @param  Size  DMA 当前写指针位置
 */
void Aimbot_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);

#ifdef __cplusplus
}
#endif

#endif /* __AIMBOT_H */
