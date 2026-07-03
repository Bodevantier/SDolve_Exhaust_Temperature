/**
 ******************************************************************************
 * @file      max31856.h
 * @brief     Minimal MAX31856 thermocouple-to-digital converter driver (SPI)
 *
 * CS_TC (PA1) is the chip-select; it passes through the U12 ISO7720DR
 * isolator and arrives at the MAX31856 as CS_ISO_TC. EN_SPI (PA3) must be
 * driven high to power the shared SPI bus isolator (U11 ISO7741DBQR) before
 * SCLK/MOSI/MISO will pass through to the sensor side.
 ******************************************************************************
 */
#ifndef MAX31856_H
#define MAX31856_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Thermocouple type select (CR1 bits 3:0) ----------------------------------*/
#define MAX31856_TC_TYPE_B   0x00U
#define MAX31856_TC_TYPE_E   0x01U
#define MAX31856_TC_TYPE_J   0x02U
#define MAX31856_TC_TYPE_K   0x03U
#define MAX31856_TC_TYPE_N   0x04U
#define MAX31856_TC_TYPE_R   0x05U
#define MAX31856_TC_TYPE_S   0x06U
#define MAX31856_TC_TYPE_T   0x07U

/* Fault status register (SR, 0x0F) bit masks -------------------------------*/
#define MAX31856_FAULT_CJRANGE  0x80U  /* Cold-junction out of range          */
#define MAX31856_FAULT_TCRANGE  0x40U  /* Thermocouple temp out of range      */
#define MAX31856_FAULT_CJHIGH   0x20U  /* Cold-junction high fault            */
#define MAX31856_FAULT_CJLOW    0x10U  /* Cold-junction low fault             */
#define MAX31856_FAULT_TCHIGH   0x08U  /* Thermocouple high fault             */
#define MAX31856_FAULT_TCLOW    0x04U  /* Thermocouple low fault              */
#define MAX31856_FAULT_OVUV     0x02U  /* Over/under-voltage fault            */
#define MAX31856_FAULT_OPEN     0x01U  /* Open thermocouple circuit          */

/**
 * @brief  Initialise the MAX31856 for continuous conversion with the given
 *         thermocouple type (MAX31856_TC_TYPE_*). SPI1 must already be
 *         initialised (MX_SPI1_Init) and EN_SPI driven high before calling.
 * @return 0 on success, 1 if the chip did not ack the register write
 *         (read-back mismatch — check wiring/EN_SPI/CS_TC).
 */
uint8_t MAX31856_Init(uint8_t tc_type);

/**
 * @brief  Read the latest linearised thermocouple temperature.
 * @param  temp_c    receives the temperature in degrees Celsius
 * @param  fault_sr  receives the fault status register (SR, 0x0F); decode
 *                    with the MAX31856_FAULT_* masks. Pass NULL to ignore.
 * @return 0 on success with no fault bits set; 1 if any fault bit is set
 *         (temp_c is still updated, but treat it as unreliable).
 */
uint8_t MAX31856_ReadTemperature(float *temp_c, uint8_t *fault_sr);

#ifdef __cplusplus
}
#endif

#endif /* MAX31856_H */
