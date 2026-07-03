/**
 ******************************************************************************
 * @file      exhaust_temperature.c
 * @brief     MAX31856 fault-bit decoding for debug/UART reporting
 ******************************************************************************
 */
#include "exhaust_temperature.h"
#include "max31856.h"

const char *ExhaustTemp_FaultString(uint8_t fault_sr)
{
    /* Open-circuit is the most actionable fault for a freshly wired K-type
     * probe (wrong terminal, broken wire), so it's checked first. */
    if (fault_sr & MAX31856_FAULT_OPEN)     { return "OPEN CIRCUIT (check T+/T- wiring)"; }
    if (fault_sr & MAX31856_FAULT_OVUV)     { return "OVER/UNDER VOLTAGE"; }
    if (fault_sr & MAX31856_FAULT_TCLOW)    { return "TC LOW"; }
    if (fault_sr & MAX31856_FAULT_TCHIGH)   { return "TC HIGH"; }
    if (fault_sr & MAX31856_FAULT_CJLOW)    { return "COLD JUNCTION LOW"; }
    if (fault_sr & MAX31856_FAULT_CJHIGH)   { return "COLD JUNCTION HIGH"; }
    if (fault_sr & MAX31856_FAULT_TCRANGE)  { return "TC RANGE"; }
    if (fault_sr & MAX31856_FAULT_CJRANGE)  { return "CJ RANGE"; }
    return "OK";
}
