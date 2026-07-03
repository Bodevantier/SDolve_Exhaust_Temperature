/**
 ******************************************************************************
 * @file      max31856.c
 * @brief     Minimal MAX31856 thermocouple-to-digital converter driver (SPI)
 ******************************************************************************
 */
#include "max31856.h"
#include "main.h"
#include "spi.h"
#include "stm32f1xx_hal.h"

/* Register addresses --------------------------------------------------------*/
#define MAX31856_REG_CR0     0x00U
#define MAX31856_REG_CR1     0x01U
#define MAX31856_REG_MASK    0x02U
#define MAX31856_REG_LTCBH   0x0CU  /* Linearised TC temp, byte 2 (MSB)      */
#define MAX31856_REG_LTCBM   0x0DU  /* Linearised TC temp, byte 1            */
#define MAX31856_REG_LTCBL   0x0EU  /* Linearised TC temp, byte 0 (LSB)      */
#define MAX31856_REG_SR      0x0FU  /* Fault status register                */

#define MAX31856_WRITE_BIT   0x80U

#define MAX31856_SPI_TIMEOUT_MS  100U

/* CR0: CMODE=1 (auto-convert), OCFAULT=01 (10 ms open-circuit detect),
 * CJ enabled, comparator fault mode, 60 Hz notch filter. */
#define MAX31856_CR0_VALUE   0x90U

static void MAX31856_WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { (uint8_t)(reg | MAX31856_WRITE_BIT), value };
    uint8_t rx[2];

    HAL_GPIO_WritePin(CS_TC_GPIO_Port, CS_TC_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), MAX31856_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(CS_TC_GPIO_Port, CS_TC_Pin, GPIO_PIN_SET);
}

static uint8_t MAX31856_ReadReg(uint8_t reg)
{
    uint8_t tx[2] = { reg, 0x00U };
    uint8_t rx[2] = { 0 };

    HAL_GPIO_WritePin(CS_TC_GPIO_Port, CS_TC_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), MAX31856_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(CS_TC_GPIO_Port, CS_TC_Pin, GPIO_PIN_SET);

    return rx[1];
}

/* Burst-read 'len' consecutive registers starting at 'reg' (auto-increment). */
static void MAX31856_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t tx[1 + 8] = { 0 };
    uint8_t rx[1 + 8] = { 0 };

    tx[0] = reg;

    HAL_GPIO_WritePin(CS_TC_GPIO_Port, CS_TC_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(len + 1U), MAX31856_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(CS_TC_GPIO_Port, CS_TC_Pin, GPIO_PIN_SET);

    for (uint8_t i = 0; i < len; ++i) { buf[i] = rx[i + 1U]; }
}

uint8_t MAX31856_Init(uint8_t tc_type)
{
    HAL_GPIO_WritePin(CS_TC_GPIO_Port, CS_TC_Pin, GPIO_PIN_SET);

    /* CR1: averaging = 1 sample (000), thermocouple type in bits 3:0 */
    MAX31856_WriteReg(MAX31856_REG_CR1, (uint8_t)(tc_type & 0x0FU));
    /* Mask off CJ/TC range fault bits we don't act on; keep the rest enabled */
    MAX31856_WriteReg(MAX31856_REG_MASK, 0x00U);
    /* CR0 last - starts continuous conversion */
    MAX31856_WriteReg(MAX31856_REG_CR0, MAX31856_CR0_VALUE);

    /* Read back CR1 to confirm the chip is actually responding on the bus */
    uint8_t cr1_readback = MAX31856_ReadReg(MAX31856_REG_CR1);
    return (cr1_readback == (tc_type & 0x0FU)) ? 0U : 1U;
}

uint8_t MAX31856_ReadTemperature(float *temp_c, uint8_t *fault_sr)
{
    uint8_t ltc[3];
    MAX31856_ReadRegs(MAX31856_REG_LTCBH, ltc, sizeof(ltc));

    uint8_t sr = MAX31856_ReadReg(MAX31856_REG_SR);
    if (fault_sr != NULL) { *fault_sr = sr; }

    /* 19-bit signed value, left-justified in 3 bytes -> shift right 5,
     * then sign-extend from bit 18. Resolution is 2^-7 = 0.0078125 C/LSB. */
    int32_t raw = ((int32_t)ltc[0] << 16) | ((int32_t)ltc[1] << 8) | (int32_t)ltc[2];
    raw >>= 5;
    if ((raw & 0x40000L) != 0) { raw |= ~0x7FFFFL; }

    *temp_c = (float)raw * 0.0078125f;

    return (sr != 0U) ? 1U : 0U;
}
