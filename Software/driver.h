/**
 * @file driver.h
 * @brief External hardware definitions and discrete SAR control pins.
 * * Declares the hardware routing required for the discrete ADC path 
 * to ensure SAR helper libraries remain modular and self-documenting.
 */

#pragma once

#include <Arduino.h>
#include <SPI.h>

extern const uint8_t PIN_DAC_CS;
extern const uint8_t PIN_CDAC_LATCH;
extern const uint8_t PIN_COMP_OUT;

/**
 * @brief Opens the Sample-and-Hold switch to freeze the analog voltage.
 */
void setHoldMode();

/**
 * @brief Closes the Sample-and-Hold switch to track the live analog signal.
 */
void setTrackMode();