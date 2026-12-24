#include "aimbot.h"
#include "usart.h"      /* 提供 huart3 的 extern 声明 */

/*==============================================================================
 *  aimbot.c —— USART3 + DMA 接收目标角度实现
 *
 *  接收链路：
 *      USART3 RX -> DMA(循环) -> 空闲中断 -> HAL_UARTEx_RxEventCallback
 *                                        -> 逐字节组行 -> 解析 -> abctrl
 *
 *  只保留「整圈传输完成 + 空闲」两种 DMA 事件，关闭半传输中断，
 *  中断频率约为「每帧一次 + 每 128 字节一次」，CPU 占用很低。
 *============================================================================*/

#define AIMBOT_UART_BUF_SIZE    128U    /* DMA 循环缓冲大小 */
#define AIMBOT_LINE_MAX         32U     /* 单行最大长度 */

static uint8_t  s_dmaBuf[AIMBOT_UART_BUF_SIZE];
static uint16_t s_lastPos = 0U;         /* 上一次处理到的 DMA 写指针位置 */
static char     s_line[AIMBOT_LINE_MAX];
static uint16_t s_lineLen = 0U;
static bool     s_dropLine = false;     /* 本行超长，丢弃到下一个 \n */

static AimbotCtrl *s_ctrl = NULL;       /* 指向主程序中的结构体 */
volatile bool     abctrl_updated  = false;
volatile uint32_t abctrl_rx_count = 0U;

/*------------------------------------------------------------------------------
 *  字符串解析：十进制角度 -> 0.01° 整数
 *----------------------------------------------------------------------------*/
static bool Aimbot_Parse(const char *s, int16_t *out)
{
    int32_t sign  = 1;
    int32_t whole = 0;
    int32_t frac  = 0;
    int32_t val;

    while (*s == ' ')
    {
        s++;
    }

    if ((*s == '+') || (*s == '-'))
    {
        if (*s == '-')
        {
            sign = -1;
        }
        s++;
    }

    if ((*s < '0') || (*s > '9'))
    {
        return false;
    }

    while ((*s >= '0') && (*s <= '9'))
    {
        if (whole <= 9999)
        {
            whole = whole * 10 + (*s - '0');
        }
        s++;
    }

    if (*s == '.')
    {
        s++;
        if ((*s < '0') || (*s > '9'))
        {
            return false;
        }
        frac = (*s - '0') * 10;
        s++;
        if ((*s >= '0') && (*s <= '9'))
        {
            frac += (*s - '0');
            s++;
        }
        /* 更多小数位直接忽略（0.01° 精度足够） */
        while ((*s >= '0') && (*s <= '9'))
        {
            s++;
        }
    }

    while (*s == ' ')
    {
        s++;
    }

    if (*s != '\0')
    {
        return false;               /* 字段里混入非法字符，整行作废 */
    }

    val = sign * (whole * 100 + frac);
    if ((val > 32767) || (val < -32768))
    {
        return false;               /* 超出 int16 表示范围 */
    }

    *out = (int16_t)val;
    return true;
}

/*------------------------------------------------------------------------------
 *  整行解析："yaw,pitch"
 *----------------------------------------------------------------------------*/
static void Aimbot_HandleLine(void)
{
    uint16_t i;
    uint16_t comma = 0U;
    bool     hasComma = false;
    int16_t  yaw;
    int16_t  pitch;

    s_line[s_lineLen] = '\0';

    for (i = 0U; i < s_lineLen; i++)
    {
        if (s_line[i] == ',')
        {
            comma = i;
            hasComma = true;
            break;
        }
    }

    if (!hasComma)
    {
        return;
    }

    s_line[comma] = '\0';

    if (!Aimbot_Parse(s_line, &yaw))
    {
        return;
    }
    if (!Aimbot_Parse(&s_line[comma + 1U], &pitch))
    {
        return;
    }

    if (s_ctrl == NULL)
    {
        return;
    }

    s_ctrl->yaw   = yaw;
    s_ctrl->pitch = pitch;
    abctrl_updated = true;
    abctrl_rx_count++;
}

/*------------------------------------------------------------------------------
 *  逐字节组行
 *----------------------------------------------------------------------------*/
static void Aimbot_FeedByte(uint8_t b)
{
    if ((b == '<') || (b == '>') || (b == '\r'))
    {
        return;                     /* 尖括号与回车忽略，交由 \n 断行 */
    }

    if (b == '\n')
    {
        if (!s_dropLine)
        {
            Aimbot_HandleLine();
        }
        s_lineLen  = 0U;
        s_dropLine = false;
        return;
    }

    if (s_lineLen < (uint16_t)(AIMBOT_LINE_MAX - 1U))
    {
        if (!s_dropLine)
        {
            s_line[s_lineLen++] = (char)b;
        }
    }
    else
    {
        s_dropLine = true;          /* 超长行，整行丢弃 */
    }
}

/*------------------------------------------------------------------------------
 *  对外接口
 *----------------------------------------------------------------------------*/
bool Aimbot_Init(AimbotCtrl *ctrl)
{
    s_lastPos  = 0U;
    s_lineLen  = 0U;
    s_dropLine = false;

    if (ctrl == NULL)
    {
        return false;
    }

    s_ctrl = ctrl;
    s_ctrl->pitch   = 0;
    s_ctrl->yaw     = 0;
    abctrl_updated  = false;
    abctrl_rx_count = 0U;

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_dmaBuf, AIMBOT_UART_BUF_SIZE) != HAL_OK)
    {
        return false;
    }

    /* 循环模式只需整圈完成与空闲事件，关闭半传输中断 */
    if (huart3.hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    }

    return true;
}

/*------------------------------------------------------------------------------
 *  接收事件处理
 *  本文件不定义全局的 HAL_UARTEx_RxEventCallback，避免与主程序中的同名回调
 *  冲突（L6200E）。请在主程序的回调里调用 Aimbot_RxEventCallback(huart, Size)。
 *----------------------------------------------------------------------------*/
void Aimbot_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    uint16_t pos;
    uint16_t n;

    if (huart->Instance != USART3)
    {
        return;
    }

    if (Size > AIMBOT_UART_BUF_SIZE)
    {
        return;                     /* 异常值，忽略 */
    }

    /* 计算本次新增数据区间，考虑循环回卷。
       HAL 在整圈传输完成时返回 Size == 缓冲长度，此时 DMA 写指针已回到 0。 */
    if (Size >= AIMBOT_UART_BUF_SIZE)
    {
        n   = (uint16_t)(AIMBOT_UART_BUF_SIZE - s_lastPos);
        pos = s_lastPos;
        s_lastPos = 0U;
    }
    else if (Size >= s_lastPos)
    {
        n   = (uint16_t)(Size - s_lastPos);
        pos = s_lastPos;
        s_lastPos = Size;
    }
    else
    {
        n   = (uint16_t)(AIMBOT_UART_BUF_SIZE - s_lastPos + Size);
        pos = s_lastPos;
        s_lastPos = Size;
    }

    while (n > 0U)
    {
        Aimbot_FeedByte(s_dmaBuf[pos]);
        pos = (uint16_t)((pos + 1U) % AIMBOT_UART_BUF_SIZE);
        n--;
    }
}
