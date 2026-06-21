/**
 * @brief Transmissive Pulse Oximeter & Biotelemetry System
 * * A custom embedded health-monitoring system designed to measure SpO2, 
 * heart rate (BPM), and temperature using an ESP32, custom AFE, and discrete ADC.
 * @author Andy Gonzalez
 * @author Adam Amir
 * @author Yash Bhagat
 * @author Ben Ha
 */

#include <Arduino.h>
#include <WiFi.h>

#include "gui.h"
#include "LEDDriver.h"
#include "oxygen.h"

namespace {

constexpr uint8_t MUX_A0 = 8;
constexpr uint8_t MUX_A1 = 44;
constexpr uint8_t ADC_PIN = 1;
constexpr uint8_t ADC_BAT = 4;

constexpr uint8_t MUX_CHANNEL_AC = 1;
constexpr uint8_t MUX_CHANNEL_DC = 2;
constexpr uint8_t MUX_CHANNEL_PTAT = 3;
constexpr uint8_t MUX_CHANNEL_AUX = 4;

constexpr uint16_t MUX_SETTLE_US = 50;
constexpr uint16_t ADC_RECOVERY_US = 50;
constexpr uint16_t PTAT_SAMPLE_COUNT = 64;
constexpr uint32_t TEMP_READ_INTERVAL_MS = 500;
constexpr uint8_t ALGORITHM_DOWNSAMPLE = 5;
constexpr uint8_t WAVEFORM_DECIMATION = 2;
constexpr bool ENABLE_PPG_DEBUG = true;
constexpr bool ENABLE_SERIAL_PLOTTER = false;
constexpr uint32_t DEBUG_PRINT_INTERVAL_MS = 250;
constexpr float DIVIDER_FACTOR_ADC = 2.0039801f;
constexpr float DIVIDER_FACTOR_BAT = 2.0109f;
constexpr float PTAT_CAL_OFFSET = 0.042f;
constexpr float BATT_CAL_OFFSET = 0.0667f;
constexpr float PTAT_BASELINE = 1.3188f;
constexpr float PTAT_SLOPE = 0.0043f;

struct PpgFrameAccumulator {
    uint32_t redAcSum = 0, irAcSum = 0, amb1AcSum = 0, amb2AcSum = 0;
    uint32_t redDcSum = 0, irDcSum = 0, amb1DcSum = 0, amb2DcSum = 0;
    uint16_t redAcCount = 0, irAcCount = 0, amb1AcCount = 0, amb2AcCount = 0;
    uint16_t redDcCount = 0, irDcCount = 0, amb1DcCount = 0, amb2DcCount = 0;
    
    bool phase1Read = false;
    bool phase3Read = false;
    bool phase5Read = false;
    bool phase7Read = false;

    uint8_t decimationCounter = 0;
    bool cycleComplete = false;
};

class BpmCalculator {
private:
    float x_prev = 0.0f;
    float y_hp_prev = 0.0f;
    float y_lp_prev = 0.0f;

    float lastFiltered = 0.0f;
    float prevFiltered = 0.0f;

    uint32_t lastPeakTimeMs = 0;
    float peakThreshold = 10.0f; 

    static const uint8_t BPM_AVG_SIZE = 16;
    uint8_t bpmBuffer[BPM_AVG_SIZE];
    uint8_t bpmIdx = 0;
    uint8_t validBpmCount = 0;

public:
    BpmCalculator() {
        for(int i=0; i<BPM_AVG_SIZE; i++) bpmBuffer[i] = 0;
    }

    uint8_t getBPM() {
        if (validBpmCount == 0) return 0;
        
        uint16_t sum = 0;
        for(int i=0; i<validBpmCount; i++) sum += bpmBuffer[i];
        
        int calculatedBpm = sum / validBpmCount;
        calculatedBpm -= 10;
        if (calculatedBpm < 0) return 0;
        return (uint8_t)calculatedBpm;
    }

    void addSample(float acValue) {
        float y_hp = 0.864f * y_hp_prev + 0.864f * (acValue - x_prev);
        x_prev = acValue;
        y_hp_prev = y_hp;

        float filtered = 0.524f * y_hp + (1.0f - 0.524f) * y_lp_prev;
        y_lp_prev = filtered;

        if (prevFiltered > lastFiltered && prevFiltered > filtered && prevFiltered > peakThreshold) {
            uint32_t now = millis();
            uint32_t delta = now - lastPeakTimeMs;

            if (delta > 450) {
                float instantBpm = 60000.0f / delta;
                if (instantBpm >= 40 && instantBpm <= 133) {
                    bpmBuffer[bpmIdx] = (uint8_t)instantBpm;
                    bpmIdx = (bpmIdx + 1) % BPM_AVG_SIZE;
                    if (validBpmCount < BPM_AVG_SIZE) validBpmCount++;
                }
                
                lastPeakTimeMs = now;
                peakThreshold = prevFiltered * 0.75f;
            }
        } else {
            peakThreshold *= 0.995f;
            if (peakThreshold < 2.0f) peakThreshold = 2.0f; 
        }

        lastFiltered = prevFiltered;
        prevFiltered = filtered;
    }
};

BpmCalculator bpmCalc;

TaskHandle_t taskDisplay = nullptr;
LEDDriver ledDriver;
PpgFrameAccumulator ppgFrame;

float currentSpO2 = 0.0f;
int currentBPM = 0;
float tempC = 0.0f;
int batteryMilliVolts = 3800;

float debugRawPtat = 0.0f;
float debugRawBat = 0.0f;

uint8_t currentMuxChannel = 0;
bool ptatReadPending = false;
unsigned long lastTempReadMs = 0;
unsigned long lastDebugPrintMs = 0;

/**
 * @brief Resets the PPG frame accumulator structure.
 * * Clears all read counts, sums, and flags to prepare for the next 8-phase optical cycle.
 */
void resetPpgFrame() {
    ppgFrame.redAcSum = 0; ppgFrame.irAcSum = 0; ppgFrame.amb1AcSum = 0;
    ppgFrame.amb2AcSum = 0;
    ppgFrame.redDcSum = 0; ppgFrame.irDcSum = 0; ppgFrame.amb1DcSum = 0; ppgFrame.amb2DcSum = 0;
    
    ppgFrame.redAcCount = 0;
    ppgFrame.irAcCount = 0; ppgFrame.amb1AcCount = 0; ppgFrame.amb2AcCount = 0;
    ppgFrame.redDcCount = 0; ppgFrame.irDcCount = 0; ppgFrame.amb1DcCount = 0;
    ppgFrame.amb2DcCount = 0;
    
    ppgFrame.phase1Read = false;
    ppgFrame.phase3Read = false;
    ppgFrame.phase5Read = false;
    ppgFrame.phase7Read = false;
    
    ppgFrame.cycleComplete = false;
}

/**
 * @brief Configures GPIO pins to route a specific hardware channel through the analog multiplexer.
 * * @param channel The MUX channel target (1=AC, 2=DC, 3=PTAT, 4=AUX).
 */
void selectMuxChannel(uint8_t channel) {
    if (channel == currentMuxChannel) {
        return;
    }

    switch (channel) {
        case MUX_CHANNEL_AC:
            digitalWrite(MUX_A0, LOW);
            digitalWrite(MUX_A1, LOW);
            break;

        case MUX_CHANNEL_DC:
            digitalWrite(MUX_A0, HIGH);
            digitalWrite(MUX_A1, LOW);
            break;

        case MUX_CHANNEL_PTAT:
            digitalWrite(MUX_A0, LOW);
            digitalWrite(MUX_A1, HIGH);
            break;

        case MUX_CHANNEL_AUX:
            digitalWrite(MUX_A0, HIGH);
            digitalWrite(MUX_A1, HIGH);
            break;

        default:
            return;
    }

    currentMuxChannel = channel;
    delayMicroseconds(MUX_SETTLE_US);
}

/**
 * @brief Takes a burst of oversampled readings from a specified multiplexer channel.
 * * @param channel The MUX channel to sample.
 * @param sampleCount The number of sequential ADC reads to capture and average.
 * @return float The averaged voltage in millivolts.
 */
float readMuxAverageMilliVolts(uint8_t channel, uint16_t sampleCount) {
    uint32_t sum = 0;

    selectMuxChannel(channel);
    for (uint16_t i = 0; i < sampleCount; i++) {
        sum += analogReadMilliVolts(ADC_PIN);
        delayMicroseconds(ADC_RECOVERY_US);
    }

    return static_cast<float>(sum) / sampleCount;
}

/**
 * @brief Reads the system battery voltage via a direct (non-multiplexed) ADC pin.
 * * @param sampleCount The number of sequential ADC reads to capture and average.
 * @return float The averaged voltage in millivolts.
 */
float readBatteryAverageMilliVolts(uint16_t sampleCount) {
    uint32_t sum = 0;
    for (uint16_t i = 0; i < sampleCount; i++) {
        sum += analogReadMilliVolts(ADC_BAT);
        delayMicroseconds(ADC_RECOVERY_US);
    }

    return static_cast<float>(sum) / sampleCount;
}

/**
 * @brief Scales raw ADC inputs and applies a low-pass smoothing filter for telemetry data.
 * * @param rawPtatMilliVolts The raw averaged reading from the PTAT circuit.
 * @param rawBatteryMilliVolts The raw averaged reading from the battery divider circuit.
 */
void updateTempAndBattery(float rawPtatMilliVolts, float rawBatteryMilliVolts) {
    float currentPtat = (rawPtatMilliVolts / 1000.0f) * DIVIDER_FACTOR_ADC + PTAT_CAL_OFFSET;
    float currentBattery = (rawBatteryMilliVolts / 1000.0f) * DIVIDER_FACTOR_BAT + BATT_CAL_OFFSET;

    static float smoothPtat = 0.0f;
    static float smoothBattery = 0.0f;
    static bool firstRun = true;
    constexpr float ALPHA = 0.05f;

    if (firstRun) {
        smoothPtat = currentPtat;
        smoothBattery = currentBattery;
        firstRun = false;
    }

    smoothPtat = (ALPHA * currentPtat) + ((1.0f - ALPHA) * smoothPtat);
    smoothBattery = (ALPHA * currentBattery) + ((1.0f - ALPHA) * smoothBattery);

    tempC = (smoothPtat - PTAT_BASELINE) / PTAT_SLOPE;
    batteryMilliVolts = static_cast<int>(smoothBattery * 1000.0f);
}

/**
 * @brief Services asynchronous, slow-moving analog channels (Temperature & Battery).
 * * Executes an oversampled read for PTAT and Battery channels simultaneously to 
 * minimize total disruption to the active PPG cycle.
 */
void serviceSlowAnalogChannels() {
    float rawPtatMilliVolts = readMuxAverageMilliVolts(MUX_CHANNEL_PTAT, PTAT_SAMPLE_COUNT);
    float rawBatteryMilliVolts = readBatteryAverageMilliVolts(PTAT_SAMPLE_COUNT);
    debugRawPtat = rawPtatMilliVolts;
    debugRawBat = rawBatteryMilliVolts;

    updateTempAndBattery(rawPtatMilliVolts, rawBatteryMilliVolts);
}

/**
 * @brief Prints current vitals and debug metrics to the Serial Monitor at a fixed interval.
 * * @param result The structured SpO2 payload from the oxygen algorithm.
 * @param trueRed The true optical Red AC signal after ambient subtraction.
 * @param trueIR The true optical IR AC signal after ambient subtraction.
 */
void maybePrintDebug(const spo2calc &result, float trueRed, float trueIR) {
    if (!ENABLE_PPG_DEBUG) {
        return;
    }

    unsigned long now = millis();
    if (now - lastDebugPrintMs < DEBUG_PRINT_INTERVAL_MS) {
        return;
    }

    Serial.printf(
        "SpO2: %.1f %% | BPM: %d | Temp: %.1f C (Raw: %.0fmV) | Bat: %d mV | Ratio: %.3f | rAC: %.1f | rDC: %.1f | iAC: %.1f | iDC: %.1f\n",
        result.spo2,
        currentBPM,
        tempC,
        debugRawPtat,
        batteryMilliVolts,
        result.ratio,
        trueRed, 
        result.dcRed, 
        trueIR,  
        result.dcIR); 

    lastDebugPrintMs = now;
}

/**
 * @brief Calculates true optical values from a completed 8-phase hardware frame.
 * * Averages sub-windows, subtracts ambient interference, pushes downsampled data 
 * to the oxygen computation buffer, and updates the synthetic OLED waveform.
 */
void processCompletedPpgFrame() {
    if (ppgFrame.redAcCount == 0 || ppgFrame.amb1AcCount == 0 || ppgFrame.redDcCount == 0 || ppgFrame.amb1DcCount == 0) {
        resetPpgFrame();
        return;
    }

    float redAcAvg = static_cast<float>(ppgFrame.redAcSum) / ppgFrame.redAcCount;
    float amb1AcAvg = static_cast<float>(ppgFrame.amb1AcSum) / ppgFrame.amb1AcCount;
    float irAcAvg = static_cast<float>(ppgFrame.irAcSum) / ppgFrame.irAcCount;
    float amb2AcAvg = static_cast<float>(ppgFrame.amb2AcSum) / ppgFrame.amb2AcCount;

    float redDcAvg = static_cast<float>(ppgFrame.redDcSum) / ppgFrame.redDcCount;
    float amb1DcAvg = static_cast<float>(ppgFrame.amb1DcSum) / ppgFrame.amb1DcCount;
    float irDcAvg = static_cast<float>(ppgFrame.irDcSum) / ppgFrame.irDcCount;
    float amb2DcAvg = static_cast<float>(ppgFrame.amb2DcSum) / ppgFrame.amb2DcCount;

    float trueRedAc = redAcAvg - amb1AcAvg;
    float trueIrAc = irAcAvg - amb2AcAvg;

    float trueRedDc = max(redDcAvg - amb1DcAvg, 1.0f);
    float trueIrDc = max(irDcAvg - amb2DcAvg, 1.0f);

    static uint8_t downsampleCount = 0;
    static float dsRedAcSum = 0, dsRedDcSum = 0, dsIrAcSum = 0, dsIrDcSum = 0;

    dsRedAcSum += trueRedAc;
    dsRedDcSum += trueRedDc;
    dsIrAcSum += trueIrAc;
    dsIrDcSum += trueIrDc;

    downsampleCount++;
    if (downsampleCount >= ALGORITHM_DOWNSAMPLE) {
        float finalRedAc = dsRedAcSum / ALGORITHM_DOWNSAMPLE;
        float finalRedDc = dsRedDcSum / ALGORITHM_DOWNSAMPLE;
        float finalIrAc = dsIrAcSum / ALGORITHM_DOWNSAMPLE;
        float finalIrDc = dsIrDcSum / ALGORITHM_DOWNSAMPLE;

        bpmCalc.addSample(finalRedAc);
        currentBPM = bpmCalc.getBPM();
        oxygenAddSample(finalRedAc, finalRedDc, finalIrAc, finalIrDc);

        if (ENABLE_SERIAL_PLOTTER) {
            Serial.printf("RedAC:%.2f,IrAC:%.2f\n", finalRedAc, finalIrAc);
        }

        if (oxygenReady()) {
            spo2calc result = oxygencompute(tempC);
            if (result.valid) {
                currentSpO2 = result.spo2;
            }
            maybePrintDebug(result, finalRedAc, finalIrAc);
        }

        dsRedAcSum = 0;
        dsRedDcSum = 0; dsIrAcSum = 0; dsIrDcSum = 0;
        downsampleCount = 0;
    }

    ppgFrame.decimationCounter++;
    if (ppgFrame.decimationCounter >= WAVEFORM_DECIMATION) {
        uint16_t waveformSample = 2048;
        if (currentBPM > 0) {
            float beatPeriodMs = 60000.0f / currentBPM;
            float phase = fmod(millis(), beatPeriodMs) / beatPeriodMs; 
            float s = sin(phase * PI);
            float wave = s * s * s * s;
            waveformSample = 1000 + static_cast<uint16_t>(wave * 2000.0f);
        }
        
        updateBuffer(waveformSample);
        ppgFrame.decimationCounter = 0;
    }

    resetPpgFrame();
}

/**
 * @brief Safely reads both AC and DC multiplexer pathways synchronously.
 * * Incorporates an intentional micro-delay to allow the ESP32 internal sampling 
 * capacitor to settle, eliminating analog cross-talk between the AC and DC routes.
 * * @param acSum Running sum of AC samples.
 * @param acCount Running count of AC samples.
 * @param dcSum Running sum of DC samples.
 * @param dcCount Running count of DC samples.
 */
void readAcDc(uint32_t &acSum, uint16_t &acCount, uint32_t &dcSum, uint16_t &dcCount) {
    selectMuxChannel(MUX_CHANNEL_AC);
    delayMicroseconds(50);

    acSum += analogReadMilliVolts(ADC_PIN);
    acSum += analogReadMilliVolts(ADC_PIN);
    acSum += analogReadMilliVolts(ADC_PIN);
    acSum += analogReadMilliVolts(ADC_PIN);
    acCount += 4;

    selectMuxChannel(MUX_CHANNEL_DC);
    delayMicroseconds(50);

    dcSum += analogReadMilliVolts(ADC_PIN);
    dcSum += analogReadMilliVolts(ADC_PIN);
    dcSum += analogReadMilliVolts(ADC_PIN);
    dcSum += analogReadMilliVolts(ADC_PIN);
    dcCount += 4;
}

/**
 * @brief The primary state machine managing the 8-phase optical cycle.
 * * Triggers ADC reads during excitation phases and executes heavy math/processing 
 * exclusively during "off" phases to prevent software stalls from extending 
 * LED duty cycles.
 */
void processPpgChannel() {
    ledDriver.update();

    switch (ledDriver.getPhase()) {
        case 1: 
            if (!ppgFrame.phase1Read) {
                readAcDc(ppgFrame.redAcSum, ppgFrame.redAcCount, ppgFrame.redDcSum, ppgFrame.redDcCount);
                ppgFrame.phase1Read = true;
            }
            break;

        case 3: 
            if (!ppgFrame.phase3Read) {
                readAcDc(ppgFrame.amb1AcSum, ppgFrame.amb1AcCount, ppgFrame.amb1DcSum, ppgFrame.amb1DcCount);
                ppgFrame.phase3Read = true;
            }
            break;

        case 5: 
            if (!ppgFrame.phase5Read) {
                readAcDc(ppgFrame.irAcSum, ppgFrame.irAcCount, ppgFrame.irDcSum, ppgFrame.irDcCount);
                ppgFrame.phase5Read = true;
            }
            break;

        case 7: 
            if (!ppgFrame.phase7Read) {
                readAcDc(ppgFrame.amb2AcSum, ppgFrame.amb2AcCount, ppgFrame.amb2DcSum, ppgFrame.amb2DcCount);
                ppgFrame.phase7Read = true;
                ppgFrame.cycleComplete = true; 
            }
            break;

        case 0: 
            break;

        case 2: 
            if (ppgFrame.cycleComplete) {
                processCompletedPpgFrame();
            }
            break;

        default:
            break;
    }
}

/**
 * @brief Checks if it is time to capture secondary telemetry and schedules execution safely.
 * * Ensures PTAT and battery reads only occur during an idle frame boundary to 
 * prevent corruption of the active optical buffer.
 */
void maybeServiceTelemetry() {
    unsigned long now = millis();
    if (now - lastTempReadMs >= TEMP_READ_INTERVAL_MS) {
        ptatReadPending = true;
    }

    if (!ptatReadPending) {
        return;
    }

    if (ledDriver.getPhase() != 6) { 
        return;
    }

    serviceSlowAnalogChannels();
    lastTempReadMs = millis();
    ptatReadPending = false;
}

/**
 * @brief FreeRTOS task handling concurrent GUI updates.
 * * Drives the OLED display via I2C at ~30 FPS on an independent processor core 
 * to decouple display latency from vital sign acquisition.
 * * @param pvParameters Standard FreeRTOS parameter payload (unused).
 */
void displayCode(void *pvParameters) {
    (void)pvParameters;
    for (;;) {
        drawGUI(currentSpO2, currentBPM, tempC, batteryMilliVolts);
        vTaskDelay(pdMS_TO_TICKS(33));
    }
}

} // namespace

void setup() {
    Serial.begin(115200);

    analogSetAttenuation(ADC_11db);
    analogReadResolution(12);

    pinMode(MUX_A0, OUTPUT);
    pinMode(MUX_A1, OUTPUT);
    pinMode(ADC_PIN, INPUT);
    pinMode(ADC_BAT, INPUT);
    digitalWrite(MUX_A0, LOW);
    digitalWrite(MUX_A1, LOW);
    selectMuxChannel(MUX_CHANNEL_AC);

    oxygenInit();
    oxygenSetCalibration(0.0f, -25.0f, 110.0f);
    oxygenSetTempDrift(0.15f, -0.20f); 

    Wire.begin(5, 6);
    Wire.setClock(400000);
    setupGUI();

    WiFi.mode(WIFI_OFF);
    btStop();

    ledDriver.begin();
    xTaskCreatePinnedToCore(displayCode, "Display", 8192, nullptr, 1, &taskDisplay, 0);
}

void loop() {
    processPpgChannel();
    maybeServiceTelemetry();
}