/**
 * @file gui.h
 * @brief OLED Display driver and user interface renderer.
 * * Manages the I2C communication with the SH1106 OLED screen to render 
 * real-time vital signs, battery telemetry, and a dynamic PPG waveform.
 */

#ifndef GUI_H
#define GUI_H

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <Wire.h>
#include <string.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define i2c_Address 0x3c 

static Adafruit_SH1106G display = Adafruit_SH1106G(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
static volatile uint16_t ppgBuffer[SCREEN_WIDTH]; 

/**
 * @brief Initializes the OLED display hardware and allocates rendering buffers.
 */
inline void setupGUI() {
    delay(250); 

    if(!display.begin(i2c_Address, true)) {
        Serial.println(F("\n\n************************************"));
        Serial.println(F("CRITICAL ERROR: OLED DISPLAY NOT DETECTED!"));
        Serial.println(F("Check your wiring to pins 5 (SDA) and 6 (SCL)."));
        Serial.println(F("Also try changing the I2C address in gui.h to 0x3D."));
        Serial.println(F("************************************\n\n"));
    } else {
        Serial.println(F("\n\n************************************"));
        Serial.println(F("OLED DISPLAY INITIALIZED SUCCESSFULLY!"));
        Serial.println(F("If the screen is STILL black, you likely have an SSD1306 chip instead of an SH1106."));
        Serial.println(F("************************************\n\n"));
    }

    display.cp437(true); 
    display.clearDisplay();
    display.display(); 
}

/**
 * @brief Shifts the waveform buffer and inserts a newly captured datapoint.
 * * @param newSample The normalized waveform coordinate to append to the display.
 */
inline void updateBuffer(uint16_t newSample) {
    memmove((void*)ppgBuffer, (void*)(ppgBuffer + 1), (SCREEN_WIDTH - 1) * sizeof(uint16_t));
    ppgBuffer[SCREEN_WIDTH - 1] = newSample;
}

/**
 * @brief Renders the complete dashboard interface to the OLED.
 * * @param spo2 The calculated blood oxygen saturation percentage.
 * @param bpm The calculated heart rate in beats per minute.
 * @param temp The live device temperature in Celsius.
 * @param battMv The internal battery voltage in millivolts.
 */
inline void drawGUI(float spo2, int bpm, float temp, int battMv) {
    display.clearDisplay();
    display.setTextColor(SH110X_WHITE);

    display.drawRect(105, 2, 18, 9, SH110X_WHITE);
    display.drawRect(123, 4, 2, 5, SH110X_WHITE);
    int barWidth = map(battMv, 3200, 3700, 0, 16);
    display.fillRect(106, 3, constrain(barWidth, 0, 16), 7, SH110X_WHITE);

    display.setTextSize(2);
    display.setCursor(0, 5);  display.print(spo2, 1); 
    display.setCursor(0, 25); display.print(bpm);
    
    display.setTextSize(1);
    display.setCursor(62, 5); display.print("SpO2%");
    display.setCursor(35, 25); display.print("BPM");

    display.setCursor(65, 25);
    display.setTextSize(2);
    display.print(temp, 1); 
    int x = display.getCursorX();
    display.setTextSize(1);
    display.setCursor(x + 1, 20); display.write(248); 
    display.setCursor(x + 8, 20); display.print("C");

    uint16_t lMin = 4095, lMax = 0;
    for(int i = 0; i < SCREEN_WIDTH; i++) {
        if(ppgBuffer[i] < lMin) lMin = ppgBuffer[i];
        if(ppgBuffer[i] > lMax) lMax = ppgBuffer[i];
    }
    
    int range = lMax - lMin;
    if (range > 50) {
        for (int i = 0; i < SCREEN_WIDTH - 1; i++) {
            int y1 = map(ppgBuffer[i], lMin, lMax, 62, 46);
            int y2 = map(ppgBuffer[i+1], lMin, lMax, 62, 46);
            display.drawLine(i, y1, i+1, y2, SH110X_WHITE);
        }
    } else {
        display.drawLine(0, 54, 127, 54, SH110X_WHITE);
    }

    display.display();
}

#endif