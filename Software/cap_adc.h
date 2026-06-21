/**
 * @file cap_adc.h
 * @brief Capacitive DAC (CDAC) and discrete SAR algorithm implementation.
 * * Manages the 14-bit binary-weighted capacitor array using cascaded 74HC595 
 * shift registers and TMUX1133/1112 switches to perform analog-to-digital conversions.
 */

#ifndef CAP_ADC_H
#define CAP_ADC_H

#include "driver.h"

/**
 * @brief Writes a 14-bit code to the CDAC shift registers.
 * * Drives the bottom plates of the binary-weighted capacitor array to either 
 * GND or V_REF by clocking data into the cascaded 74HC595s.
 * * @param value The 14-bit digital value (0–16383) to apply to the CDAC.
 */
inline void setCdacVoltage(uint16_t value) {
    value &= 0x3FFF; 

    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
    SPI.transfer16(value);
    SPI.endTransaction();

    digitalWrite(PIN_CDAC_LATCH, HIGH);
    delayMicroseconds(1); 
    digitalWrite(PIN_CDAC_LATCH, LOW);
}

/**
 * @brief Executes a 14-bit Successive Approximation Register (SAR) conversion.
 * * Freezes the analog sample and performs a binary search utilizing the CDAC 
 * array and an external comparator to determine the digital equivalent.
 * * @return uint16_t The finalized 14-bit digital representation of the sampled voltage.
 */
inline uint16_t performSARCDAC() {
    uint16_t result = 0;

    setHoldMode();
    delayMicroseconds(1); 

    for (int bit = 13; bit >= 0; bit--) {
        uint16_t testVal = result | (1u << bit);

        setCdacVoltage(testVal);
        delayMicroseconds(10); 

        if (digitalRead(PIN_COMP_OUT) == HIGH) {
            result = testVal;
        }
    }

    setTrackMode();

    return result; 
}

#endif