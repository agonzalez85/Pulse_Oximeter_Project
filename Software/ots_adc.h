/**
 * @file ots_adc.h
 * @brief Off-The-Shelf (OTS) DAC discrete SAR algorithm implementation.
 * * Manages the AD5621 12-bit SPI Digital-to-Analog Converter to perform 
 * analog-to-digital conversions alongside an external comparator.
 */

#ifndef OTS_ADC_H
#define OTS_ADC_H

#include "driver.h"

/**
 * @brief Writes a 12-bit code to the AD5621 DAC over SPI.
 * * @param value The 12-bit digital value (0–4095) to convert to an analog output.
 */
inline void setOtsDacVoltage(uint16_t value) {
    value &= 0x0FFF;                    
    uint16_t frame = (value << 2);      

    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE1));
    digitalWrite(PIN_DAC_CS, LOW);      
    SPI.transfer16(frame);
    digitalWrite(PIN_DAC_CS, HIGH);     
    SPI.endTransaction();
}

/**
 * @brief Executes a 12-bit Successive Approximation Register (SAR) conversion.
 * * Freezes the analog sample and performs a binary search utilizing the AD5621 
 * and an external comparator to determine the digital equivalent.
 * * @return uint16_t The finalized 12-bit digital representation of the sampled voltage.
 */
inline uint16_t performSAROffTheShelf() {
    uint16_t result = 0;

    setHoldMode();
    delayMicroseconds(1); 

    for (int bit = 11; bit >= 0; bit--) {
        uint16_t testVal = result | (1u << bit);

        setOtsDacVoltage(testVal);
        delayMicroseconds(10); 

        if (digitalRead(PIN_COMP_OUT) == HIGH) {
            result = testVal;
        }
    }

    setTrackMode();

    return result; 
}

#endif