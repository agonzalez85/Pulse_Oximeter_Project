#ifndef OXYGEN_H
#define OXYGEN_H

#include <Arduino.h>

/**
 * @struct spo2calc
 * @brief Holds the results and intermediate values of a completed SpO2 calculation.
 */
typedef struct {
  float spo2;   ///< Final calculated blood oxygen percentage
  float ratio;  ///< Raw Ratio of Ratios (R)
  float dcRed;  ///< Average DC baseline for Red LED
  float dcIR;   ///< Average DC baseline for IR LED
  float acRed;  ///< RMS AC value for Red LED (heartbeat pulse)
  float acIR;   ///< RMS AC value for IR LED (heartbeat pulse)
  bool valid;   ///< True if calculation succeeded, False if signals were invalid
} spo2calc;

/**
 * @brief Initializes or resets the oxygen calculation buffers.
 * * Clears the underlying AC/DC data arrays and resets the write pointer.
 */
void oxygenInit();

/**
 * @brief Sets the baseline polynomial coefficients for the SpO2 curve.
 * * @param a Second-order coefficient.
 * @param b First-order coefficient (baseline at 25C).
 * @param c Y-intercept offset (baseline at 25C).
 */
void oxygenSetCalibration(float a, float b, float c);

/**
 * @brief Sets the thermal drift scalars for dynamic temperature compensation.
 * * @param driftB Change in the 'b' coefficient per degree Celsius from 25C.
 * @param driftC Change in the 'c' coefficient per degree Celsius from 25C.
 */
void oxygenSetTempDrift(float driftB, float driftC);

/**
 * @brief Pushes a completed, ambient-subtracted optical frame into the circular buffer.
 * * @param redAC True optical AC signal from the Red LED.
 * @param redDC True optical DC baseline from the Red LED.
 * @param irAC  True optical AC signal from the IR LED.
 * @param irDC  True optical DC baseline from the IR LED.
 */
void oxygenAddSample(float redAC, float redDC, float irAC, float irDC);

/**
 * @brief Checks if the buffer has accumulated enough samples to compute a valid reading.
 * * @return true if buffer is full; false otherwise.
 */
bool oxygenReady();

/**
 * @brief Computes SpO2 factoring in live temperature compensation.
 * * @param currentTempC The live device temperature in Celsius to calculate thermal drift.
 * @return spo2calc A structure containing the final percentage and raw AC/DC parameters.
 */
spo2calc oxygencompute(float currentTempC);

#endif