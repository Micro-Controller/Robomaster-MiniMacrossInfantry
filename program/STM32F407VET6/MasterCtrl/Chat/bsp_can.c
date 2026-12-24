#include "bsp_can.h"

/*==============================================================================
 *  bsp_can.c  —— STM32F407VET6 (HAL 库) 通用 CAN 驱动实现
 *  可独立使用；接收采用 中断 + 环形队列 方式。
 *============================================================================*/

/*---------------------------- 全局对象 ------------------------------------*/
#if (CAN1_HANDLE_ALREADY_DEFINED == 0)
CAN_HandleTypeDef hcan1;                 /* 本库自行定义 HAL 句柄 */
#endif

CAN_t can;                               /* 兼容旧式访问：can.CAN_RxMsg ... */

/*---------------------------- 接收环形队列 --------------------------------*/
static CAN_MsgTypeDef   s_rxQueue[CAN_RX_QUEUE_LEN];
static volatile uint16_t s_rxHead = 0U;              /* 写入位置（中断） */
static volatile uint16_t s_rxTail = 0U;              /* 读出位置（主循环） */
static volatile uint16_t s_rxCount = 0U;             /* 当前帧数 */

/*---------------------------- 内部函数 ------------------------------------*/

#if (CAN1_HANDLE_ALREADY_DEFINED == 0)
/**
 * @brief  CAN 引脚与时钟初始化（仅独立初始化模式使用）
 */
static void can_gpio_init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    CAN_GPIO_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();

    /* 发送引脚 PA12 - CAN1_TX */
    GPIO_InitStruct.Pin       = CAN_TX_PIN;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = CAN_GPIO_AF;
    HAL_GPIO_Init(CAN_GPIO_PORT, &GPIO_InitStruct);

    /* 接收引脚 PA11 - CAN1_RX */
    GPIO_InitStruct.Pin       = CAN_RX_PIN;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    HAL_GPIO_Init(CAN_GPIO_PORT, &GPIO_InitStruct);
}
#endif

/**
 * @brief  CAN 过滤器初始化（接收全部帧，不区分 ID）
 */
static bool can_filter_init(void)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterBank           = 0;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0x0000;
    filter.FilterIdLow          = 0x0000;
    filter.FilterMaskIdHigh     = 0x0000;   /* 掩码全 0 = 全部接收 */
    filter.FilterMaskIdLow      = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14;

    return (HAL_CAN_ConfigFilter(&hcan1, &filter) == HAL_OK);
}

/*---------------------------- 对外接口 ------------------------------------*/

bool can_init(void)
{
    __HAL_RCC_CAN1_CLK_ENABLE();   /* 保证 CAN1 时钟已开（配置过滤器需要） */

#if (CAN1_HANDLE_ALREADY_DEFINED == 0)
    can_gpio_init();

    hcan1.Instance                  = CANx;
    hcan1.Init.Prescaler            = CAN_PRESCALER;
    hcan1.Init.Mode                 = CAN_MODE_NORMAL;
    hcan1.Init.SyncJumpWidth        = CAN_SJW;
    hcan1.Init.TimeSeg1             = CAN_BS1;
    hcan1.Init.TimeSeg2             = CAN_BS2;
    hcan1.Init.TimeTriggeredMode    = DISABLE;
    hcan1.Init.AutoBusOff           = ENABLE;   /* 自动离线管理，总线异常后可恢复 */
    hcan1.Init.AutoWakeUp           = DISABLE;
    hcan1.Init.AutoRetransmission   = ENABLE;   /* 失败自动重发 */
    hcan1.Init.ReceiveFifoLocked    = DISABLE;
    hcan1.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
        return false;
    }
#endif

    if (!can_filter_init())
    {
        return false;
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        return false;
    }

    /* 使能 FIFO0 接收中断 */
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_NVIC_SetPriority(CAN_RX_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN_RX_IRQn);

    can_ResetRx();
    return true;
}

bool can_SendMsg(const CAN_MsgTypeDef *msg)
{
    CAN_TxHeaderTypeDef txHeader = {0};
    uint32_t            mailbox   = 0U;
    uint32_t            tick;

    txHeader.IDE  = msg->IDE;
    txHeader.RTR  = msg->RTR;
    txHeader.DLC  = (msg->DLC > 8U) ? 8U : msg->DLC;
    txHeader.TransmitGlobalTime = DISABLE;

    if (msg->IDE == CAN_ID_EXT)
    {
        txHeader.ExtId = msg->ExtId & 0x1FFFFFFFU;
    }
    else
    {
        txHeader.StdId = msg->StdId & 0x7FFU;
    }

    /* 等待空闲发送邮箱（带超时，避免死等） */
    tick = HAL_GetTick();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
        if ((HAL_GetTick() - tick) > 10U)
        {
            return false;
        }
    }

    if (HAL_CAN_AddTxMessage(&hcan1, &txHeader, (uint8_t *)msg->Data, &mailbox) != HAL_OK)
    {
        return false;
    }

    /* 同步保存到发送缓冲，方便调用方查看 */
    can.CAN_TxMsg = *msg;
    return true;
}

bool can_SendStd(uint16_t stdId, const uint8_t *data, uint8_t len)
{
    CAN_MsgTypeDef msg = {0};
    uint8_t i;

    msg.IDE    = CAN_ID_STD;
    msg.RTR    = CAN_RTR_DATA;
    msg.StdId  = stdId;
    msg.DLC    = (len > 8U) ? 8U : len;
    for (i = 0U; i < msg.DLC; i++)
    {
        msg.Data[i] = data[i];
    }
    return can_SendMsg(&msg);
}

bool can_SendExt(uint32_t extId, const uint8_t *data, uint8_t len)
{
    CAN_MsgTypeDef msg = {0};
    uint8_t i;

    msg.IDE    = CAN_ID_EXT;
    msg.RTR    = CAN_RTR_DATA;
    msg.ExtId  = extId;
    msg.DLC    = (len > 8U) ? 8U : len;
    for (i = 0U; i < msg.DLC; i++)
    {
        msg.Data[i] = data[i];
    }
    return can_SendMsg(&msg);
}

bool can_ReceiveMsg(CAN_MsgTypeDef *msg)
{
    uint32_t primask;
    bool     ok = false;

    if (msg == NULL)
    {
        return false;
    }

    /* 临界区，避免与接收中断竞争 */
    primask = __get_PRIMASK();
    __disable_irq();

    if (s_rxCount > 0U)
    {
        *msg      = s_rxQueue[s_rxTail];
        s_rxTail  = (uint16_t)((s_rxTail + 1U) % CAN_RX_QUEUE_LEN);
        s_rxCount--;
        ok = true;
    }

    __set_PRIMASK(primask);
    return ok;
}

uint16_t can_Available(void)
{
    return s_rxCount;
}

void can_ResetRx(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    s_rxHead        = 0U;
    s_rxTail        = 0U;
    s_rxCount       = 0U;
    can.rxFrameFlag = false;

    __set_PRIMASK(primask);
}

/**
 * @brief  HAL 接收回调：每收到一帧即进入，写入环形队列
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader;
    CAN_MsgTypeDef     *dst;
    uint8_t             raw[8];
    uint16_t            next;
    uint8_t             i;

    if (hcan != &hcan1)
    {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U)
    {
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rxHeader, raw) != HAL_OK)
        {
            break;
        }

        next = (uint16_t)((s_rxHead + 1U) % CAN_RX_QUEUE_LEN);
        if (next == s_rxTail)
        {
            /* 队列已满：丢弃最旧一帧 */
            s_rxTail = (uint16_t)((s_rxTail + 1U) % CAN_RX_QUEUE_LEN);
            if (s_rxCount > 0U)
            {
                s_rxCount--;
            }
        }

        dst = &s_rxQueue[s_rxHead];
        dst->IDE   = rxHeader.IDE;
        dst->RTR   = rxHeader.RTR;
        dst->DLC   = (uint8_t)rxHeader.DLC;
        dst->ExtId = (rxHeader.IDE == CAN_ID_EXT) ? rxHeader.ExtId : 0U;
        dst->StdId = (rxHeader.IDE == CAN_ID_STD) ? rxHeader.StdId : 0U;
        for (i = 0U; i < 8U; i++)
        {
            dst->Data[i] = (i < dst->DLC) ? raw[i] : 0U;
        }

        s_rxHead  = next;
        s_rxCount++;
    }

    /* 更新最新帧与标志位（供轮询方式使用） */
    if (s_rxCount > 0U)
    {
        uint16_t last = (uint16_t)((s_rxHead + CAN_RX_QUEUE_LEN - 1U) % CAN_RX_QUEUE_LEN);
        can.CAN_RxMsg  = s_rxQueue[last];
        can.rxFrameFlag = true;
    }
}

#if (CAN_USE_BUILTIN_IRQ == 1)
/**
 * @brief  CAN1 RX0 中断入口（独立使用时由本库提供）
 */
void CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}
#endif

/*==============================================================================
 *  应用层协议实现（与 BSP_F103/bsp_can.c 完全一致）
 *      ExtId = [TAG:bit28][FRAG:bit27][CMD:23..16][DST:15..8][SRC:7..0]
 *============================================================================*/

#define CAN_APP_TAG_BIT          0x10000000UL      /* bit28：板间协议标识，恒为 1 */
#define CAN_APP_FRAG_BIT         0x08000000UL      /* bit27：结构体分片标志 */
#define CAN_APP_MSG_QUEUE_LEN    8U

static uint8_t  s_nodeAddr = 1U;                   /* 本机节点地址 */

/* 普通消息队列 */
static CanAppFrame_t   s_msgQueue[CAN_APP_MSG_QUEUE_LEN];
static uint8_t         s_msgHead  = 0U;
static uint8_t         s_msgTail  = 0U;
static uint8_t         s_msgCount = 0U;

/* 结构体重组状态 */
static uint8_t  s_fragBuf[CAN_FRAG_BUF_SIZE];
static uint16_t s_fragLen     = 0U;
static uint8_t  s_fragType    = 0U;
static uint8_t  s_fragSrc     = 0U;
static uint8_t  s_fragTotal   = 0U;
static uint8_t  s_fragNext    = 0U;
static bool     s_fragActive  = false;
static bool     s_structReady = false;
static uint8_t  s_structType  = 0U;
static uint8_t  s_structSrc   = 0U;
static uint16_t s_structLen   = 0U;

void Can_SetNodeAddr(uint8_t addr)
{
    if (addr != CAN_APP_BROADCAST)      /* 本机地址不能是广播地址 */
    {
        s_nodeAddr = addr;
    }
}

uint8_t Can_GetNodeAddr(void)
{
    return s_nodeAddr;
}

/* 组一帧并交给驱动层发送 */
static bool can_app_send_raw(uint8_t dst, uint8_t cmd, bool frag, const uint8_t *data, uint8_t dlc)
{
    CAN_MsgTypeDef msg = {0};
    uint8_t i;

    msg.IDE   = CAN_ID_EXT;
    msg.RTR   = CAN_RTR_DATA;
    msg.ExtId = CAN_APP_TAG_BIT
              | (frag ? CAN_APP_FRAG_BIT : 0UL)
              | ((uint32_t)cmd << 16)
              | ((uint32_t)dst << 8)
              | (uint32_t)s_nodeAddr;
    msg.DLC   = dlc;
    for (i = 0U; i < dlc; i++)
    {
        msg.Data[i] = data[i];
    }
    return can_SendMsg(&msg);
}

bool Can_SendTo(uint8_t dst, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t buf[CAN_APP_DATA_MAX] = {0};
    uint8_t i;

    if (len > CAN_APP_DATA_MAX)
    {
        len = CAN_APP_DATA_MAX;
    }
    for (i = 0U; i < len; i++)
    {
        buf[i] = (data != NULL) ? data[i] : 0U;
    }
    return can_app_send_raw(dst, cmd, false, buf, len);
}

bool Can_SendBroadcast(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    return Can_SendTo(CAN_APP_BROADCAST, cmd, data, len);
}

bool Can_SendStruct(uint8_t dst, uint8_t type, const void *data, uint16_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint8_t  frame[8];
    uint16_t off;
    uint8_t  seg;
    uint8_t  total;
    uint8_t  i;

    if (len > (uint16_t)(255U * CAN_APP_FRAG_PAYLOAD))
    {
        return false;                       /* 超出分片能力 */
    }

    total = (uint8_t)((len + CAN_APP_FRAG_PAYLOAD - 1U) / CAN_APP_FRAG_PAYLOAD);
    if (total == 0U)
    {
        total = 1U;                         /* len == 0 也发一片 */
    }

    for (seg = 0U; seg < total; seg++)
    {
        uint8_t n = CAN_APP_FRAG_PAYLOAD;

        off = (uint16_t)seg * CAN_APP_FRAG_PAYLOAD;
        if ((uint32_t)off + (uint32_t)n > (uint32_t)len)
        {
            n = (uint8_t)(len - off);
        }

        frame[0] = seg;
        frame[1] = total;
        for (i = 0U; i < n; i++)
        {
            frame[2U + i] = (p != NULL) ? p[off + i] : 0U;
        }

        if (!can_app_send_raw(dst, type, true, frame, (uint8_t)(n + 2U)))
        {
            return false;
        }
    }
    return true;
}

/* 收一帧分片并累积到重组缓冲 */
static void can_app_feed_frag(const CAN_MsgTypeDef *raw, uint8_t type)
{
    uint8_t seg;
    uint8_t total;
    uint8_t n;
    uint8_t i;

    if (raw->DLC < 2U)
    {
        return;
    }

    seg   = raw->Data[0];
    total = raw->Data[1];
    n     = (uint8_t)(raw->DLC - 2U);
    if (n > CAN_APP_FRAG_PAYLOAD)
    {
        n = CAN_APP_FRAG_PAYLOAD;
    }

    if (seg == 0U)                          /* 新的一包开始 */
    {
        s_fragLen    = 0U;
        s_fragTotal  = total;
        s_fragNext   = 0U;
        s_fragType   = type;
        s_fragSrc    = (uint8_t)(raw->ExtId & 0xFFU);
        s_fragActive = (total != 0U);
    }

    if (!s_fragActive)
    {
        return;                             /* 中途插入的帧，丢弃 */
    }
    if ((total != s_fragTotal) || (type != s_fragType))
    {
        s_fragActive = false;               /* 与本包不符 */
        return;
    }
    if (seg < s_fragNext)
    {
        return;                             /* 重复帧，忽略 */
    }
    if (seg > s_fragNext)
    {
        s_fragActive = false;               /* 丢片，本包作废 */
        return;
    }
    if ((uint32_t)s_fragLen + (uint32_t)n > CAN_FRAG_BUF_SIZE)
    {
        s_fragActive = false;
        return;
    }

    for (i = 0U; i < n; i++)
    {
        s_fragBuf[s_fragLen + i] = raw->Data[2U + i];
    }
    s_fragLen = (uint16_t)(s_fragLen + n);
    s_fragNext++;

    if (s_fragNext >= s_fragTotal)          /* 收齐 */
    {
        s_fragActive  = false;
        s_structType  = s_fragType;
        s_structSrc   = s_fragSrc;
        s_structLen   = s_fragLen;
        s_structReady = true;
    }
}

/* 把驱动层队列里的帧全部取出并分发 */
static void can_app_pump(void)
{
    CAN_MsgTypeDef raw;

    while (can_ReceiveMsg(&raw))
    {
        uint8_t dst;
        uint8_t src;
        uint8_t cmd;
        bool    frag;
        uint8_t i;

        if (raw.IDE != CAN_ID_EXT)
        {
            continue;
        }
        if ((raw.ExtId & CAN_APP_TAG_BIT) == 0UL)
        {
            continue;                       /* 非板间协议报文（如电机报文），跳过 */
        }

        frag = (raw.ExtId & CAN_APP_FRAG_BIT) != 0UL;
        dst  = (uint8_t)((raw.ExtId >> 8) & 0xFFU);
        if ((dst != CAN_APP_BROADCAST) && (dst != s_nodeAddr))
        {
            continue;                       /* 不是发给本机的 */
        }
        src = (uint8_t)(raw.ExtId & 0xFFU);
        cmd = (uint8_t)((raw.ExtId >> 16) & 0xFFU);

        if (frag)
        {
            can_app_feed_frag(&raw, cmd);
            continue;
        }

        if (s_msgCount < CAN_APP_MSG_QUEUE_LEN)
        {
            CanAppFrame_t *f = &s_msgQueue[s_msgHead];

            f->src = src;
            f->dst = dst;
            f->cmd = cmd;
            f->len = (raw.DLC > CAN_APP_DATA_MAX) ? CAN_APP_DATA_MAX : raw.DLC;
            for (i = 0U; i < CAN_APP_DATA_MAX; i++)
            {
                f->data[i] = (i < f->len) ? raw.Data[i] : 0U;
            }
            s_msgHead = (uint8_t)((s_msgHead + 1U) % CAN_APP_MSG_QUEUE_LEN);
            s_msgCount++;
        }
    }
}

bool Can_Poll(CanAppFrame_t *frame)
{
    if (frame == NULL)
    {
        return false;
    }

    can_app_pump();

    if (s_msgCount == 0U)
    {
        return false;
    }

    *frame    = s_msgQueue[s_msgTail];
    s_msgTail = (uint8_t)((s_msgTail + 1U) % CAN_APP_MSG_QUEUE_LEN);
    s_msgCount--;
    return true;
}

bool Can_RecvStruct(uint8_t *type, uint8_t *src, void *out, uint16_t outCap, uint16_t *outLen)
{
    uint16_t i;

    can_app_pump();

    if (!s_structReady)
    {
        return false;
    }
    if (s_structLen > outCap)
    {
        s_structReady = false;              /* 缓冲区不够，丢弃 */
        return false;
    }

    if (type != NULL) { *type = s_structType; }
    if (src  != NULL) { *src  = s_structSrc;  }
    if (out  != NULL)
    {
        for (i = 0U; i < s_structLen; i++)
        {
            ((uint8_t *)out)[i] = s_fragBuf[i];
        }
    }
    if (outLen != NULL) { *outLen = s_structLen; }

    s_structReady = false;
    return true;
}
