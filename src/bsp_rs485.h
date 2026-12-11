#ifndef BSP_RS485_H
#define BSP_RS485_H

#include <stdint.h>

/**
 * RS485 收发方向控制
 *
 * 硬件连接（以微雪 SP3485 模块为例）：
 *   STM32 PA9  (USART1_TX) -> 模块 DI
 *   STM32 PA10 (USART1_RX) <- 模块 RO
 *   STM32 PB0              -> 模块 RSE（DE/RE 二合一）
 *   3.3V                   -> 模块 UCC
 *   GND                    -> 模块 GND
 *
 * RSE 电平：高 = 发送，低 = 接收
 */

void RS485_Init(void);
void RS485_TxMode(void);
void RS485_RxMode(void);

/**
 * 阻塞发送一段数据，自动完成 发送->等待TC->切回接收 的时序。
 * 返回 0 成功，非 0 失败。
 */
int  RS485_Send(const uint8_t *buf, uint16_t len);

#endif /* BSP_RS485_H */
