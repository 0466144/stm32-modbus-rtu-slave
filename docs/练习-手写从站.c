/*
 * Hand-write Modbus RTU slave - 5 stages
 * Requirements: see 练习-手写从站-要求.md
 * Fill in TODO markers, compile and test after each stage.
 */

#include <stdint.h>
#include <string.h>

#define MB_SLAVE_ADDR        0x01
#define MB_HOLDING_NUM       10
#define MB_RX_BUF_SIZE       128
#define MB_TX_BUF_SIZE       128
#define MB_FRAME_GAP_TICKS   5

#define REG_AI_VALUE         0
#define REG_AI_RAW           1
#define REG_DI_STATUS        2
#define REG_DO_STATUS        3
#define REG_DEVICE_ID        4
#define REG_FW_VERSION       5

static uint16_t holding_regs[MB_HOLDING_NUM];
static uint8_t  rx_buf[MB_RX_BUF_SIZE];
static volatile uint16_t rx_len = 0;
static volatile uint8_t  frame_ready = 0;
static volatile uint16_t idle_ticks = 0;
static uint16_t frame_len = 0;
static uint8_t  tx_buf[MB_TX_BUF_SIZE];

static uint16_t crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

static uint8_t  g_tx_data[MB_TX_BUF_SIZE];
static uint16_t g_tx_len = 0;
static void rs485_send(const uint8_t *buf, uint16_t len)
{
    memcpy(g_tx_data, buf, len);
    g_tx_len = len;
}

/* ===== STAGE 1: data receive (already done) ===== */
void MB_RxByte(uint8_t byte)
{
    if (frame_ready) {
        return;
    }
    if (rx_len < MB_RX_BUF_SIZE) {
        rx_buf[rx_len++] = byte;
    }
    idle_ticks = 0;
}

void MB_TimerTick100us(void)
{
    if (rx_len > 0 && !frame_ready) {
        idle_ticks++;
        if (idle_ticks >= MB_FRAME_GAP_TICKS) {
            frame_len   = rx_len;
            frame_ready = 1;
        }
    }
}

/* ===== STAGE 2-5: skeletons (fill in one by one) ===== */

/* STAGE 4 - MB_SendException
 * in : addr, func, code
 * out: build 5-byte frame in tx_buf, call rs485_send(tx_buf, 5)
 * hint: tx_buf[1] = func | 0x80 ; CRC over first 3 bytes, low byte first
 * detail: see 练习-手写从站-要求.md */
static void MB_SendException(uint8_t addr, uint8_t func, uint8_t code)
{
    uint16_t crc;

    tx_buf[0] = addr;
    tx_buf[1] = func | 0x80;
    tx_buf[2] = code;

    crc = crc16(tx_buf, 3);
    tx_buf[3] = (uint8_t)(crc & 0xFF);
    tx_buf[4] = (uint8_t)(crc >> 8);

    rs485_send(tx_buf, 5);
}

/* STAGE 3 - MB_Handle03
 * in : complete request frame + len
 * out: build read response in tx_buf, call rs485_send
 * hint: start=(buf[2]<<8)|buf[3], num=(buf[4]<<8)|buf[5]
 *       check range -> addr,0x03,byte_count, data BIG endian, CRC little endian
 *       response length = 3 + 2*num + 2
 * detail: see 练习-手写从站-要求.md */
static void MB_Handle03(const uint8_t *buf, uint16_t len)
{
    uint8_t  addr = buf[0];
    uint16_t start, num, i, byte_count, crc;

    if (len < 8) return;

    start = (buf[2] << 8) | buf[3];
    num   = (buf[4] << 8) | buf[5];

    if (num == 0 || num > 125 || (start + num) > MB_HOLDING_NUM)
    {
        MB_SendException(addr, 0x03, 0x02);
        return;
    }

    byte_count = num * 2;

    tx_buf[0] = addr;
    tx_buf[1] = 0x03;
    tx_buf[2] = (uint8_t)byte_count;

    for (i = 0; i < num; i++)
    {
        uint16_t v = holding_regs[start + i];
        tx_buf[3 + i*2] = (uint8_t)(v >> 8);
        tx_buf[4 + i*2] = (uint8_t)(v & 0xFF);
    }

    crc = crc16(tx_buf, 3 + byte_count);
    tx_buf[3 + byte_count] = (uint8_t)(crc & 0xFF);
    tx_buf[4 + byte_count] = (uint8_t)(crc >> 8);

    rs485_send(tx_buf, 5 + byte_count);
}

/* STAGE 5 - MB_Handle06
 * in : complete request frame + len
 * out: update holding_regs, echo request + CRC, call rs485_send
 * hint: check OUT-OF-RANGE first, then READ-ONLY regs (0/1/2/4/5)
 *       normal response = echo first 6 bytes + CRC, total 8 bytes
 * detail: see 练习-手写从站-要求.md */
static void MB_Handle06(const uint8_t *buf, uint16_t len)
{
    uint8_t  addr = buf[0];
    uint16_t reg, val, crc;

    if (len < 8) return;

    reg = (buf[2] << 8) | buf[3];
    val = (buf[4] << 8) | buf[5];

    if (reg >= MB_HOLDING_NUM)
    {
        MB_SendException(addr, 0x06, 0x02);
        return;
    }

    if (reg == 0 || reg == 1 || reg == 2 || reg == 4 || reg == 5)
    {
        MB_SendException(addr, 0x06, 0x02);
        return;
    }

    holding_regs[reg] = val;

    memcpy(tx_buf, buf, 6);
    crc = crc16(tx_buf, 6);
    tx_buf[6] = (uint8_t)(crc & 0xFF);
    tx_buf[7] = (uint8_t)(crc >> 8);

    rs485_send(tx_buf, 8);
}

/* STAGE 2 - MB_ParseFrame
 * in : complete frame + len (frame_ready already set)
 * out: dispatch to Handle03 / Handle06 / SendException
 * hint: 1) len<4 return  2) addr check (0 = broadcast)
 *       3) CRC: calc=crc16(buf,len-2), recv=buf[len-2]|(buf[len-1]<<8)
 *       4) switch(buf[1]): 0x03 / 0x06 / default->exception 0x01
 * detail: see 练习-手写从站-要求.md */
static void MB_ParseFrame(const uint8_t *buf, uint16_t len)
{
    uint8_t addr, func;
    uint16_t crc_calc, crc_recv;

    if (len < 4) return;

    addr = buf[0];
    if (addr != MB_SLAVE_ADDR && addr != 0x00) return;

    crc_calc = crc16(buf, len - 2);
    crc_recv = (buf[len-1] << 8) | buf[len-2];
    if (crc_calc != crc_recv) return;

    func = buf[1];
    switch (func) {
        case 0x03: MB_Handle03(buf, len); break;
        case 0x06: MB_Handle06(buf, len); break;
        default:   MB_SendException(addr, func, 0x01); break;
    }
}

/* ===== Main loop ===== */
void MB_Poll(void)
{
    uint8_t buf[MB_RX_BUF_SIZE];
    uint16_t len;

    if (!frame_ready) return;

    len = frame_len;
    if (len > MB_RX_BUF_SIZE) len = MB_RX_BUF_SIZE;
    memcpy(buf, rx_buf, len);
    rx_len = 0;
    idle_ticks = 0;
    frame_ready = 0;

    MB_ParseFrame(buf, len);
}

/* ===== Test entry (do not modify) ===== */
#include <stdio.h>

static void feed_frame(const uint8_t *frame, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) MB_RxByte(frame[i]);
    for (uint8_t t = 0; t < 6; t++) MB_TimerTick100us();
}

static int check_tx(const char *name, const uint8_t *expect, uint16_t elen)
{
    printf("%s: ", name);
    if (g_tx_len != elen) { printf("FAIL (len %u expect %u)\n", g_tx_len, elen); return 0; }
    for (uint16_t i = 0; i < elen; i++) {
        printf("%02X ", g_tx_data[i]);
        if (g_tx_data[i] != expect[i]) { printf("<- FAIL at byte %u\n", i); return 0; }
    }
    printf("PASS\n");
    return 1;
}

int main(void)
{
    int pass = 1;
    holding_regs[REG_DEVICE_ID]  = 0x1001;
    holding_regs[REG_FW_VERSION] = 0x0100;

    /* Test 1: 03 read reg0,reg1 -> 01 03 04 00 00 00 00 FA 33 */
    uint8_t req1[]  = {0x01,0x03,0x00,0x00,0x00,0x02,0xC4,0x0B};
    uint8_t exp1[]  = {0x01,0x03,0x04,0x00,0x00,0x00,0x00,0xFA,0x33};
    feed_frame(req1, 8);
    MB_Poll();
    pass &= check_tx("T1 03-read ", exp1, 9);

    /* Test 2: 06 write reg3=1 -> echo 01 06 00 03 00 01 B8 0A */
    uint8_t req2[]  = {0x01,0x06,0x00,0x03,0x00,0x01,0xB8,0x0A};
    uint8_t exp2[]  = {0x01,0x06,0x00,0x03,0x00,0x01,0xB8,0x0A};
    feed_frame(req2, 8);
    MB_Poll();
    pass &= check_tx("T2 06-write", exp2, 8);
    printf("   reg3 = 0x%04X (expect 0x0001)\n", holding_regs[3]);
    if (holding_regs[3] != 1) pass = 0;

    /* Test 3: 04 illegal function -> exception 01 84 01 82 C0 */
    uint8_t req3[]  = {0x01,0x04,0x00,0x00,0x00,0x01,0x31,0xCA};
    uint8_t exp3[]  = {0x01,0x84,0x01,0x82,0xC0};
    feed_frame(req3, 8);
    MB_Poll();
    pass &= check_tx("T3 except  ", exp3, 5);

    printf("\n%s\n", pass ? "ALL PASS - slave is complete" : "FAIL - check the stages");
    return 0;
}
