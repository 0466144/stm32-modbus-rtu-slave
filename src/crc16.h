#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>

/**
 * Modbus RTU 使用的 CRC16（多项式 0xA001，初值 0xFFFF）
 * 注意：Modbus 帧中 CRC 低字节在前、高字节在后
 */
uint16_t CRC16_Modbus(const uint8_t *buf, uint16_t len);

#endif /* CRC16_H */
