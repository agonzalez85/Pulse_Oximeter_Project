/**
 * @file LEDDriver.h
 * @brief Optical excitation state machine.
 * * Controls the precise timing and sequential toggling of the Red and IR LEDs 
 * to ensure synchronous ambient light subtraction.
 */

#pragma once

#include <Arduino.h>

/**
 * @class LEDDriver
 * @brief Manages the 8-phase deterministic optical sequencing.
 */
class LEDDriver {
  private:
    const uint8_t pinRed = 2; 
    const uint8_t pinIR = 3;  

    unsigned long lastMicros;   
    unsigned long currentDelay; 
    uint8_t phaseStep;          

  public:
    unsigned long settleTimeUS = 2000; 
    unsigned long readTimeUS = 500;    

    /**
     * @brief Constructor mapping internal state trackers.
     */
    LEDDriver() {
      lastMicros = 0;
      currentDelay = 0;
      phaseStep = 0;
    }

    /**
     * @brief Retrieves the current active phase of the optical cycle.
     * @return uint8_t The integer phase ID (0-7).
     */
    uint8_t getPhase() const {
      return phaseStep;
    }

    /**
     * @brief Configures GPIO pins and initializes the state machine.
     */
    void begin() {
      pinMatrixOutDetach(pinRed, false, false);
      pinMatrixOutDetach(pinIR, false, false);

      pinMode(pinRed, OUTPUT);
      pinMode(pinIR, OUTPUT);

      resetCycle(); 
    }

    /**
     * @brief Resets the optical frame back to Phase 0 cleanly.
     */
    void resetCycle() {
      turnRedOn();
      phaseStep = 0;
      currentDelay = settleTimeUS;
      lastMicros = micros();
    }

    /**
     * @brief Advances the state machine if the current phase timing has expired.
     */
    void update() {
      unsigned long currentMicros = micros();

      if (currentMicros - lastMicros < currentDelay) {
        return;
      }

      lastMicros = currentMicros;
      uint8_t nextPhase = (phaseStep + 1) % 8;

      switch (nextPhase) {
        case 0: 
          turnRedOn();
          currentDelay = settleTimeUS;
          break;
        case 1: 
          currentDelay = readTimeUS;
          break;
        case 2: 
          turnAllOff();
          currentDelay = settleTimeUS;
          break;
        case 3: 
          currentDelay = readTimeUS;
          break;
        case 4: 
          turnIROn();
          currentDelay = settleTimeUS;
          break;
        case 5: 
          currentDelay = readTimeUS;
          break;
        case 6: 
          turnAllOff();
          currentDelay = settleTimeUS;
          break;
        case 7: 
          currentDelay = readTimeUS;
          break;
      }
      
      phaseStep = nextPhase;
    }

    /**
     * @brief Energizes the Red LED and disables the IR LED.
     */
    void turnRedOn() {
      digitalWrite(pinIR, LOW);
      digitalWrite(pinRed, HIGH);
    }

    /**
     * @brief Energizes the IR LED and disables the Red LED.
     */
    void turnIROn() {
      digitalWrite(pinRed, LOW);
      digitalWrite(pinIR, HIGH);
    }

    /**
     * @brief Disables all optical emissions.
     */
    void turnAllOff() {
      digitalWrite(pinRed, LOW);
      digitalWrite(pinIR, LOW);
    }
};