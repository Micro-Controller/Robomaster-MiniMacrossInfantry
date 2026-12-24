/**
 * @file    crsf.c
 * @brief   CRSF 协议解析实现（STM32F407VET6 / HAL库 / DMA + IDLE，自动刷新版）
 *
 * 设计变更：
 *  - 帧解析从主循环搬进 IDLE 中断里完成；解析完直接写 h->rx.channel[]
 *  - 失联检测：用户在 SysTick_Handler 里调 CRSF_OnTick()，每 1ms 跑一次
 *  - 主程序不再需要调用任何刷新函数，直接读 hcrsf.rx.channel[] / hcrsf.rx.failsafe
 *  - 旧的 CRSF_Update / CRSF_CheckFailsafe 已删除
 */

#include "crsf.h"
#include <string.h>

const int InitValue[10] = {CRSF_CH_VALUE_CENTER,CRSF_CH_VALUE_CENTER,CRSF_CH_VALUE_CENTER,CRSF_CH_VALUE_CENTER,
   CRSF_CH_VALUE_MIN,CRSF_CH_VALUE_MIN,CRSF_CH_VALUE_MIN,CRSF_CH_VALUE_MIN,CRSF_CH_VALUE_MIN,CRSF_CH_VALUE_CENTER};

/* ============================================================
 *  内部：CRC8 (polynomial 0xD5, init 0x00, no final xor)
 *  与 TBS/Crossfire 一致，也即 dvb_s2_crc8
 * ============================================================ */
static uint8_t CRSF_CRC8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x80U) {
                crc = (uint8_t)((crc << 1) ^ 0xD5U);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* ============================================================
 *  内部：从 rx_buf 解析一帧（在中断上下文里调用）
 *  返回 true 表示成功解出通道帧并已写入 h->rx.channel[]
 * ============================================================ */
static bool CRSF_ParseFrameInPlace(CRSF_Handle_t *h)
{
    const uint8_t *buf = h->rx_buf;
    uint16_t total = h->rx_len;

    if (total < 4) {
        return false;
    }

    /* 找帧首 */
    uint16_t idx = 0;
    while (idx < total && buf[idx] != CRSF_SYNC_BYTE) {
        idx++;
    }
    if (idx >= total) {
        return false;
    }

    uint16_t remain = (uint16_t)(total - idx);
    if (remain < 4) {
        return false;
    }

    uint8_t len_field = buf[idx + 1];
    if (len_field == 0 || len_field > CRSF_MAX_PAYLOAD_LEN) {
        return false;
    }
    /* betaflight/ELRS 实际帧：len_field 包含 type+payload+crc，所以总长 = len_field + 2 */
    uint16_t frame_len = (uint16_t)(len_field + 2);
    if (frame_len > remain) {
        return false;   /* 不完整 */
    }

    /* CRC 校验：覆盖 type + payload（不含 crc 字节本身）= len_field - 1 字节 */
    uint8_t crc_calc = CRSF_CRC8(&buf[idx + 2], len_field - 1);
    uint8_t crc_recv = buf[idx + frame_len - 1];
    if (crc_calc != crc_recv) {
        return false;
    }

    uint8_t type         = buf[idx + 2];
    uint8_t payload_len  = (uint8_t)(len_field - 2); /* 减 type 字节和 crc 字节 */
    const uint8_t *payload = &buf[idx + 3];

    /* 只关心通道帧（如需扩展 GPS/电池等可在此分支） */
    if (type == CRSF_FRAME_TYPE_CHANNELS && payload_len >= 22) {
        /* 解包 16 通道（11 位按位流连续打包） */
        for (uint8_t i = 0; i < CRSF_MAX_CHANNELS; i++) {
            uint16_t bit_pos  = (uint16_t)(i * 11);
            uint16_t byte_pos = (uint16_t)(bit_pos >> 3);
            uint8_t  bit_off  = (uint8_t)(bit_pos & 7);

            uint32_t v = (uint32_t)payload[byte_pos];
            if (byte_pos + 1 < 22) {
                v |= (uint32_t)payload[byte_pos + 1] << 8;
            }
            if (byte_pos + 2 < 22) {
                v |= (uint32_t)payload[byte_pos + 2] << 16;
            }
            h->rx.channel[i] = (uint16_t)((v >> bit_off) & 0x7FF);
        }
        h->rx.last_rx_tick = HAL_GetTick();
        h->rx.failsafe     = false;
        h->rx.new_frame    = true;
        return true;
    }

    return false;
}

/* ============================================================
 *  内部：发送遥测帧
 * ============================================================ */
static CRSF_Status_t CRSF_SendFrame(CRSF_Handle_t *h,
                                    uint8_t type,
                                    const uint8_t *payload,
                                    uint8_t payload_len)
{
    if (h == NULL || h->huart == NULL) {
        return CRSF_ERR_ARGS;
    }
    if (payload_len + 4 > CRSF_FRAME_MAX_LEN) {
        return CRSF_ERR_TOO_LONG;
    }
    if (h->huart->gState != HAL_UART_STATE_READY) {
        /* 正在发，避免覆盖；用户可自行重试或换 DMA TX */
        return CRSF_ERR_BUSY;
    }

    /* 组帧：addr | len | type | payload | crc
     * len_field = type(1) + payload(N) + crc(1) = N + 2 */
    uint8_t len_field = (uint8_t)(payload_len + 2);
    h->tx_buf[0] = CRSF_ADDRESS_RADIO;   /* 飞控发给接收机 */
    h->tx_buf[1] = len_field;
    h->tx_buf[2] = type;
    if (payload_len > 0) {
        memcpy(&h->tx_buf[3], payload, payload_len);
    }
    /* CRC 覆盖 type + payload（不含 crc 字节本身）= len_field - 1 字节 */
    h->tx_buf[3 + payload_len] = CRSF_CRC8(&h->tx_buf[2], len_field - 1);

    uint16_t total = (uint16_t)(3 + payload_len + 1);

    /* 阻塞发送（最简方案，遥测频率通常很低） */
    if (HAL_UART_Transmit(h->huart, h->tx_buf, total, 20) != HAL_OK) {
        return CRSF_ERR_BUSY;
    }
    return CRSF_OK;
}

/* ============================================================
 *  公共：初始化
 * ============================================================ */
CRSF_Status_t CRSF_Init(CRSF_Handle_t *h, UART_HandleTypeDef *huart)
{
    if (h == NULL || huart == NULL) {
        return CRSF_ERR_ARGS;
    }
    if (huart->hdmarx == NULL) {
        /* 没配 RX DMA，无法工作 */
        return CRSF_ERR_ARGS;
    }

    h->huart      = huart;
    h->rx_len     = 0;
    h->timeout_ms = CRSF_DEFAULT_TIMEOUT_MS;
    memset(h->rx_buf, 0, sizeof(h->rx_buf));
    memset(h->tx_buf, 0, sizeof(h->tx_buf));

    /* 通道初始化为中位 */
    for (uint8_t i = 0; i < CRSF_MAX_CHANNELS; i++) {
        h->rx.channel[i] = InitValue[i];
    }
    h->rx.failsafe     = false;
    h->rx.last_rx_tick  = HAL_GetTick();
    h->rx.new_frame    = false;

    /* 使能 IDLE 中断 */
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);

    /* 启动 DMA 接收 */
    if (HAL_UART_Receive_DMA(huart, h->rx_buf, CRSF_FRAME_MAX_LEN) != HAL_OK) {
        return CRSF_ERR_BUSY;
    }

    return CRSF_OK;
}

/* ============================================================
 *  公共：USARTx_IRQHandler 中调用
 *  在中断里完成 IDLE 检测 → 帧解析 → 通道写入 → 重启 DMA
 *  注意：解析耗时约 5~10us（F407@168MHz），不会显著占用 CPU
 * ============================================================ */
void CRSF_OnUartIrq(CRSF_Handle_t *h)
{
    if (h == NULL || h->huart == NULL) {
        return;
    }

    /* 只处理 IDLE 标志 */
    if (__HAL_UART_GET_FLAG(h->huart, UART_FLAG_IDLE) == RESET) {
        return;
    }
    /* 清 IDLE 标志 */
    __HAL_UART_CLEAR_IDLEFLAG(h->huart);

    /* 取 DMA 剩余计数值反推收到的字节数 */
    uint16_t dma_remain = (uint16_t)__HAL_DMA_GET_COUNTER(h->huart->hdmarx);
    uint16_t recv = (uint16_t)(CRSF_FRAME_MAX_LEN - dma_remain);

    /* 停 DMA（防止 rx_buf 被改写） */
    HAL_UART_DMAStop(h->huart);

    if (recv >= 4 && recv <= CRSF_FRAME_MAX_LEN) {
        h->rx_len = recv;
        /* 中断里直接解析并写通道 */
        (void)CRSF_ParseFrameInPlace(h);
    } else {
        h->rx_len = 0;
    }

    /* 重启 DMA 准备接收下一帧 */
    HAL_UART_Receive_DMA(h->huart, h->rx_buf, CRSF_FRAME_MAX_LEN);
}

/* ============================================================
 *  公共：周期性失联检测（建议 1ms 一次）
 *  默认由 HAL_SYSTICK_Callback 自动调用
 * ============================================================ */
void CRSF_OnTick(CRSF_Handle_t *h)
{
    if (h == NULL || h->huart == NULL) {
        return;
    }

    uint32_t dt = HAL_GetTick() - h->rx.last_rx_tick;
    if (dt >= h->timeout_ms) {
        if (!h->rx.failsafe) {
            /* 由非失联转入失联：钳通道至中位 */
            for (uint8_t i = 0; i < CRSF_MAX_CHANNELS; i++) {
                h->rx.channel[i] = InitValue[i];
            }
        }
        h->rx.failsafe = true;
    }
    /* 反向：失联 → 收到新帧时在 IRQ 里已经清掉了，这里不重复清 */
}

/* ============================================================
 *  失联检测的调用入口：必须由用户在 SysTick_Handler 里调用
 *
 *  注意：CubeMX 默认生成的 SysTick_Handler 只调用 HAL_IncTick()，
 *  不会触发 HAL_SYSTICK_Callback，因此无法依赖弱回调自动跑。
 *  请在 stm32f4xx_it.c 的 SysTick_Handler 里手动加：
 *
 *      extern CRSF_Handle_t hcrsf;
 *      void SysTick_Handler(void)
 *      {
 *          HAL_IncTick();
 *          CRSF_OnTick(&hcrsf);     // 加这一行
 *      }
 * ============================================================ */

/* ============================================================
 *  公共：遥测发送
 *  CRSF Battery 帧 payload（9 字节）:
 *    [0..1] voltage   (uint16, big-endian, 单位 0.1V)
 *    [2..4] current   (uint24, big-endian, 单位 0.01A)
 *    [5..7] capacity  (uint24, big-endian, 单位 mAh)
 *    [8]    remaining (uint8,  0~100 %)
 * ============================================================ */
CRSF_Status_t CRSF_SendBattery(CRSF_Handle_t *h, const CRSF_Battery_t *b)
{
    if (h == NULL || b == NULL) {
        return CRSF_ERR_ARGS;
    }

    uint8_t payload[9];
    uint16_t voltage_u  = (uint16_t)(b->voltage * 10.0f);  /* 0.1V */
    uint32_t current_u  = (uint32_t)(b->current * 100.0f); /* 0.01A */
    uint32_t capacity_u = 0;                                 /* 用户没传容量，置 0 */

    payload[0] = (uint8_t)(voltage_u >> 8);
    payload[1] = (uint8_t)(voltage_u & 0xFF);
    payload[2] = (uint8_t)((current_u >> 16) & 0xFF);
    payload[3] = (uint8_t)((current_u >> 8) & 0xFF);
    payload[4] = (uint8_t)(current_u & 0xFF);
    payload[5] = (uint8_t)((capacity_u >> 16) & 0xFF);
    payload[6] = (uint8_t)((capacity_u >> 8) & 0xFF);
    payload[7] = (uint8_t)(capacity_u & 0xFF);
    payload[8] = (uint8_t)(b->capacity_remaining & 0xFF);

    return CRSF_SendFrame(h, CRSF_FRAME_TYPE_BATTERY, payload, sizeof(payload));
}

/* ============================================================
 *  公共：姿态遥测
 *  payload（6 字节）：
 *    [0..1] pitch *10  (int16, big-endian, deg)
 *    [2..3] roll  *10  (int16, big-endian, deg)
 *    [4..5] yaw   *10  (int16, big-endian, deg)
 * ============================================================ */
CRSF_Status_t CRSF_SendAttitude(CRSF_Handle_t *h, const CRSF_Attitude_t *a)
{
    if (h == NULL || a == NULL) {
        return CRSF_ERR_ARGS;
    }
    int16_t p = (int16_t)(a->pitch * 10.0f);
    int16_t r = (int16_t)(a->roll  * 10.0f);
    int16_t y = (int16_t)(a->yaw   * 10.0f);

    uint8_t payload[6];
    payload[0] = (uint8_t)(p >> 8);
    payload[1] = (uint8_t)(p & 0xFF);
    payload[2] = (uint8_t)(r >> 8);
    payload[3] = (uint8_t)(r & 0xFF);
    payload[4] = (uint8_t)(y >> 8);
    payload[5] = (uint8_t)(y & 0xFF);

    return CRSF_SendFrame(h, CRSF_FRAME_TYPE_ATTITUDE, payload, sizeof(payload));
}

/* ============================================================
 *  公共：自定义帧
 * ============================================================ */
CRSF_Status_t CRSF_SendCustom(CRSF_Handle_t *h, uint8_t type,
                              const uint8_t *payload, uint8_t len)
{
    if (h == NULL || (len > 0 && payload == NULL)) {
        return CRSF_ERR_ARGS;
    }
    return CRSF_SendFrame(h, type, payload, len);
}
