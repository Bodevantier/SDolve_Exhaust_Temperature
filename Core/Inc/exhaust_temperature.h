/**
 ******************************************************************************
 * @file      exhaust_temperature.h
 * @brief     MAX31856 fault-bit decoding for debug/UART reporting
 ******************************************************************************
 */
#ifndef EXHAUST_TEMPERATURE_H
#define EXHAUST_TEMPERATURE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Translate a MAX31856 fault status register (SR, 0x0F) into a
 *         short human-readable description for debug output.
 * @param  fault_sr  fault status register value (0 = no fault)
 * @return "OK" if no bit is set, otherwise the name of the
 *         highest-priority fault bit currently set.
 */
const char *ExhaustTemp_FaultString(uint8_t fault_sr);

#ifdef __cplusplus
}
#endif

#endif /* EXHAUST_TEMPERATURE_H */
