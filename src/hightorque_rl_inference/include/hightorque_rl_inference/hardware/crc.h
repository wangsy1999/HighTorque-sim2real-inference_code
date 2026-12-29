#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_CRC_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_CRC_H

#include <cstdint>

namespace hightorque_hw
{

uint8_t getCrc8CheckSum(const uint8_t* pchMessage, unsigned int dwLength, uint8_t ucCRC8);
uint16_t crcCcitt(uint16_t crc, const uint8_t* buffer, uint16_t len);

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_CRC_H
