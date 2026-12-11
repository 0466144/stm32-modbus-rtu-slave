#include "bsp_rs485.h"
#include "main.h"   /* CubeMX 生成的引脚宏 */

extern UART_HandleTypeDef huart1;

void RS485_Init(void)
{
    /* 上电默认接收，避免霸占总线 */
    RS485_RxMode();
}

void RS485_TxMode(void)
{
    HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);
}

void RS485_RxMode(void)
{
    HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
}

int RS485_Send(const uint8_t *buf, uint16_t len)
{
    if (buf == 0 || len == 0)
    {
        return -1;
    }

    RS485_TxMode();

    /*
     * 关键点 1：HAL_UART_Transmit 返回时，最后一个字节可能还在移位寄存器里。
     * 如果此时立刻拉低 RSE，末尾字节会被截断，从站表现为“偶发丢帧/CRC 错”。
     * 所以必须等 UART_FLAG_TC（发送完成）再切回接收。
     */
    if (HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 100) != HAL_OK)
    {
        RS485_RxMode();
        return -2;
    }

    /* 关键点 2：加超时保护，避免 TC 异常时死等 */
    uint32_t tick = HAL_GetTick();
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
    {
        if (HAL_GetTick() - tick > 10)
        {
            break;
        }
    }

    RS485_RxMode();
    return 0;
}
