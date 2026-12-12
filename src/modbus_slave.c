#include "modbus_slave.h"
#include "crc16.h"
#include "bsp_rs485.h"
#include "main.h"      /* 提供 __disable_irq / __enable_irq 等 CMSIS 接口 */

#include <string.h>

/* ---------------- 内部状态 ---------------- */
static uint16_t holding_regs[MB_HOLDING_NUM];

static uint8_t           rx_buf[MB_RX_BUF_SIZE];
static volatile uint16_t rx_len      = 0;
static volatile uint8_t  frame_ready = 0;
static volatile uint16_t idle_ticks  = 0;
static uint16_t          frame_len   = 0;

static uint8_t tx_buf[MB_TX_BUF_SIZE];

/* ---------------- 内部函数声明 ---------------- */
static void MB_HandleFrame(const uint8_t *buf, uint16_t len);
static void MB_SendException(uint8_t addr, uint8_t func, uint8_t code);
static void MB_Handle03(const uint8_t *buf, uint16_t len);
static void MB_Handle06(const uint8_t *buf, uint16_t len);

/* ---------------- 初始化 ---------------- */
void MB_Init(void)
{
    memset(holding_regs, 0, sizeof(holding_regs));
    holding_regs[REG_DEVICE_ID]  = 0x1001;   /* 自定义设备型号 */
    holding_regs[REG_FW_VERSION] = 0x0100;   /* v1.0 */

    rx_len      = 0;
    frame_ready = 0;
    idle_ticks  = 0;
    frame_len   = 0;
}

/* ---------------- 接收：中断上下文 ---------------- */
void MB_RxByte(uint8_t byte)
{
    /* 上一帧还没被主循环取走，直接丢弃，避免缓冲区被写乱 */
    if (frame_ready)
    {
        return;
    }

    if (rx_len < MB_RX_BUF_SIZE)
    {
        rx_buf[rx_len++] = byte;
    }
    idle_ticks = 0;
}

/* ---------------- 3.5 字符超时判帧：中断上下文 ---------------- */
void MB_TimerTick100us(void)
{
    if (rx_len > 0 && !frame_ready)
    {
        idle_ticks++;
        if (idle_ticks >= MB_FRAME_GAP_TICKS)
        {
            frame_len   = rx_len;
            frame_ready = 1;
        }
    }
}

/* ---------------- 主循环调用 ---------------- */
void MB_Poll(void)
{
    uint8_t  buf[MB_RX_BUF_SIZE];
    uint16_t len;

    if (!frame_ready)
    {
        return;
    }

    /* 关中断拷贝，避免拷贝途中被新字节改写 */
    __disable_irq();
    len = frame_len;
    if (len > MB_RX_BUF_SIZE)
    {
        len = MB_RX_BUF_SIZE;
    }
    memcpy(buf, rx_buf, len);
    rx_len      = 0;
    idle_ticks  = 0;
    frame_ready = 0;
    __enable_irq();

    MB_HandleFrame(buf, len);
}

/* ---------------- 帧解析 ---------------- */
static void MB_HandleFrame(const uint8_t *buf, uint16_t len)
{
    uint8_t  addr;
    uint8_t  func;
    uint16_t crc_calc;
    uint16_t crc_recv;

    /* 最短合法帧：地址 + 功能码 + 数据(至少 0) + CRC(2)，这里按 03/06 要求 >= 8 */
    if (len < 4)
    {
        return;
    }

    addr = buf[0];

    /* 地址不匹配直接忽略；0 是广播地址，只执行不回应 */
    if (addr != MB_SLAVE_ADDR && addr != 0x00)
    {
        return;
    }

    /* CRC 校验：低字节在前 */
    crc_calc = CRC16_Modbus(buf, (uint16_t)(len - 2));
    crc_recv = (uint16_t)buf[len - 2] | ((uint16_t)buf[len - 1] << 8);
    if (crc_calc != crc_recv)
    {
        return;   /* CRC 错，静默丢弃，这是 Modbus 的标准行为 */
    }

    func = buf[1];

    switch (func)
    {
        case 0x03:
            MB_Handle03(buf, len);
            break;

        case 0x06:
            MB_Handle06(buf, len);
            break;

        default:
            if (addr != 0x00)
            {
                MB_SendException(addr, func, 0x01);   /* 非法功能码 */
            }
            break;
    }
}

/* ---------------- 03：读保持寄存器 ---------------- */
static void MB_Handle03(const uint8_t *buf, uint16_t len)
{
    uint8_t  addr  = buf[0];
    uint16_t start;
    uint16_t num;
    uint16_t i;
    uint16_t byte_count;
    uint16_t crc;

    if (len < 8)
    {
        return;
    }

    start = ((uint16_t)buf[2] << 8) | buf[3];
    num   = ((uint16_t)buf[4] << 8) | buf[5];

    /* 数量 1~125，且不能越界 */
    if (num == 0 || num > 125 || ((uint32_t)start + num) > MB_HOLDING_NUM)
    {
        if (addr != 0x00)
        {
            MB_SendException(addr, 0x03, 0x02);   /* 非法数据地址 */
        }
        return;
    }

    byte_count = num * 2;
    if ((uint16_t)(3 + byte_count + 2) > MB_TX_BUF_SIZE)
    {
        return;
    }

    tx_buf[0] = addr;
    tx_buf[1] = 0x03;
    tx_buf[2] = (uint8_t)byte_count;

    for (i = 0; i < num; i++)
    {
        uint16_t v = holding_regs[start + i];
        tx_buf[3 + i * 2] = (uint8_t)(v >> 8);
        tx_buf[4 + i * 2] = (uint8_t)(v & 0xFF);
    }

    crc = CRC16_Modbus(tx_buf, (uint16_t)(3 + byte_count));
    tx_buf[3 + byte_count] = (uint8_t)(crc & 0xFF);
    tx_buf[4 + byte_count] = (uint8_t)(crc >> 8);

    RS485_Send(tx_buf, (uint16_t)(5 + byte_count));
}

/* ---------------- 06：写单个保持寄存器 ---------------- */
static void MB_Handle06(const uint8_t *buf, uint16_t len)
{
    uint8_t  addr = buf[0];
    uint16_t reg;
    uint16_t val;
    uint16_t crc;

    if (len < 8)
    {
        return;
    }

    reg = ((uint16_t)buf[2] << 8) | buf[3];
    val = ((uint16_t)buf[4] << 8) | buf[5];

    if (reg >= MB_HOLDING_NUM)
    {
        if (addr != 0x00)
        {
            MB_SendException(addr, 0x06, 0x02);
        }
        return;
    }

    /* 只允许写 DO / 温控输入/阈值/模式；AI、DI、设备信息、报警状态只读 */
    if (reg == REG_AI_VALUE || reg == REG_AI_RAW || reg == REG_DI_STATUS
        || reg == REG_DEVICE_ID || reg == REG_FW_VERSION
        || reg == REG_TEMP_ALARM)
    {
        if (addr != 0x00)
        {
            MB_SendException(addr, 0x06, 0x02);
        }
        return;
    }

    holding_regs[reg] = val;
    MB_OnWriteReg(reg, val);

    /* 06 的正常响应就是原样回显请求帧 */
    if (addr == 0x00)
    {
        return;
    }

    memcpy(tx_buf, buf, 6);
    crc = CRC16_Modbus(tx_buf, 6);
    tx_buf[6] = (uint8_t)(crc & 0xFF);
    tx_buf[7] = (uint8_t)(crc >> 8);
    RS485_Send(tx_buf, 8);
}

/* ---------------- 异常响应 ---------------- */
static void MB_SendException(uint8_t addr, uint8_t func, uint8_t code)
{
    uint16_t crc;

    tx_buf[0] = addr;
    tx_buf[1] = (uint8_t)(func | 0x80);
    tx_buf[2] = code;

    crc = CRC16_Modbus(tx_buf, 3);
    tx_buf[3] = (uint8_t)(crc & 0xFF);
    tx_buf[4] = (uint8_t)(crc >> 8);

    RS485_Send(tx_buf, 5);
}

/* ---------------- 寄存器访问 ---------------- */
uint16_t MB_GetReg(uint16_t addr)
{
    if (addr >= MB_HOLDING_NUM)
    {
        return 0;
    }
    return holding_regs[addr];
}

void MB_SetReg(uint16_t addr, uint16_t val)
{
    if (addr < MB_HOLDING_NUM)
    {
        holding_regs[addr] = val;
    }
}

/* ---------------- 弱函数默认实现 ---------------- */
#if defined(__GNUC__)
__attribute__((weak))
#elif defined(__CC_ARM)
__weak
#endif
void MB_OnWriteReg(uint16_t addr, uint16_t val)
{
    (void)addr;
    (void)val;
    /* 默认什么也不做，由 app_main.c 重写 */
}
