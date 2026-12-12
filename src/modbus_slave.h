#ifndef MODBUS_SLAVE_H
#define MODBUS_SLAVE_H

#include <stdint.h>

/* ---------------- 可配置项 ---------------- */
#define MB_SLAVE_ADDR        0x01    /* 从站地址，1~247 */
#define MB_HOLDING_NUM       10      /* 保持寄存器数量 */
#define MB_RX_BUF_SIZE       128
#define MB_TX_BUF_SIZE       128

/*
 * 3.5 字符超时判帧：
 * 115200 8N1 下 1 字符 = 10 bit，3.5 字符 ≈ 304us。
 * 定时器节拍 100us，取 5 个节拍（500us）留余量。
 * 如果你的波特率改成 9600，需要把这里改成 40 左右。
 */
#define MB_FRAME_GAP_TICKS   5

/* ---------------- 寄存器地址映射 ---------------- */
#define REG_AI_VALUE         0   /* 4-20mA 换算后的工程量 */
#define REG_AI_RAW           1   /* ADC 原始码值 */
#define REG_DI_STATUS        2   /* DI 状态，bit0 = DI1 */
#define REG_DO_STATUS        3   /* DO 状态，bit0 = DO1 */
#define REG_DEVICE_ID        4   /* 设备型号，固定值 */
#define REG_FW_VERSION       5   /* 固件版本，如 0x0100 = v1.0 */
#define REG_TEMP_SIM         6   /* 模拟温度输入 0~1000 = 0.0~100.0℃（可写） */
#define REG_TEMP_LIMIT       7   /* 超温阈值，默认 800 = 80.0℃（可写） */
#define REG_TEMP_ALARM       8   /* 报警状态：1=超温（只读展示） */
#define REG_TEMP_MODE        9   /* 0=手动DO，1=自动温控（可写） */

/* ---------------- 接口 ---------------- */
void MB_Init(void);

/* 主循环里调用：有完整帧就解析并响应 */
void MB_Poll(void);

/* USART1 接收中断里调用，每次喂 1 字节 */
void MB_RxByte(uint8_t byte);

/* TIM3 100us 中断里调用 */
void MB_TimerTick100us(void);

uint16_t MB_GetReg(uint16_t addr);
void     MB_SetReg(uint16_t addr, uint16_t val);

/*
 * 写寄存器回调（弱函数）。
 * 在 app_main.c 里重写它，就能在主机写 06 时驱动继电器等外设。
 * 注意：本函数在“解析上下文”里被调用，不要放耗时操作。
 */
void MB_OnWriteReg(uint16_t addr, uint16_t val);

#endif /* MODBUS_SLAVE_H */
