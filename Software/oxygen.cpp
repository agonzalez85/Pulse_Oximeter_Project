#include "oxygen.h"
#include <math.h>

#define BUFFER_SIZE 100 // Buffer of completed red/IR frame samples (5 seconds at 20Hz).

static float redAcBuffer[BUFFER_SIZE];
static float redDcBuffer[BUFFER_SIZE];
static float irAcBuffer[BUFFER_SIZE];
static float irDcBuffer[BUFFER_SIZE];

static uint16_t bufferIdx = 0;
static bool isBufferFull = false;

// Defaults match the current linear estimate until calibrated with hardware.
static float cal_a = 0.0f;
static float cal_b = -25.0f;
static float cal_c = 110.0f;

// Thermal drift coefficients (change per degree C from 25C baseline)
static float drift_b = 0.0f;
static float drift_c = 0.0f;

void oxygenSetCalibration(float a, float b, float c) {
    cal_a = a;
    cal_b = b;
    cal_c = c;
}

void oxygenSetTempDrift(float driftB, float driftC) {
    drift_b = driftB;
    drift_c = driftC;
}

void oxygenInit() {
    bufferIdx = 0;
    isBufferFull = false;

    for (int i = 0; i < BUFFER_SIZE; i++) {
        redAcBuffer[i] = 0.0f;
        redDcBuffer[i] = 0.0f;
        irAcBuffer[i] = 0.0f;
        irDcBuffer[i] = 0.0f;
    }
}

void oxygenAddSample(float redAC, float redDC, float irAC, float irDC) {
    redAcBuffer[bufferIdx] = redAC;
    redDcBuffer[bufferIdx] = redDC;
    irAcBuffer[bufferIdx] = irAC;
    irDcBuffer[bufferIdx] = irDC;
    bufferIdx++;

    if (bufferIdx >= BUFFER_SIZE) {
        bufferIdx = 0;
        isBufferFull = true;
    }
}

bool oxygenReady() {
    return isBufferFull;
}

static float calcMean(const float *buffer, int size) {
    float sum = 0.0f;

    for (int i = 0; i < size; i++) {
        sum += buffer[i];
    }

    return sum / size;
}

static float calcRMS_ac(const float *buffer, float dc, int size) {
    float sumSquares = 0.0f;

    for (int i = 0; i < size; i++) {
        float ac = buffer[i] - dc;
        sumSquares += ac * ac;
    }

    return sqrt(sumSquares / size);
}

spo2calc oxygencompute(float currentTempC) {
    spo2calc result;

    // Hardware DC provides baseline
    result.dcRed = calcMean(redDcBuffer, BUFFER_SIZE);
    result.dcIR = calcMean(irDcBuffer, BUFFER_SIZE);
    
    // Hardware AC provides heartbeat waveform (calcRMS_ac automatically centers it)
    result.acRed = calcRMS_ac(redAcBuffer, result.dcRed, BUFFER_SIZE);
    result.acIR = calcRMS_ac(irAcBuffer, result.dcIR, BUFFER_SIZE);

    result.valid = false;
    result.ratio = 0.0f;
    result.spo2 = 0.0f;

    if (result.dcRed <= 0.0f || result.dcIR <= 0.0f ||
        result.acRed <= 0.0f || result.acIR <= 0.0f) {
        return result;
    }

    float redRatio = result.acRed / result.dcRed;
    float irRatio = result.acIR / result.dcIR;

    if (irRatio <= 0.0f) {
        return result;
    }

    result.ratio = redRatio / irRatio;

    // --- Dynamic Temperature Compensation ---
    // Calculate the delta from a standard 25.0C room temperature baseline
    float tempDelta = currentTempC - 25.0f;
    
    // Scale the coefficients based on the thermal drift characteristics of the LED
    float active_cal_b = cal_b + (drift_b * tempDelta);
    float active_cal_c = cal_c + (drift_c * tempDelta);

    result.spo2 = (cal_a * result.ratio * result.ratio) + (active_cal_b * result.ratio) + active_cal_c;

    if (result.spo2 > 100.0f) result.spo2 = 100.0f;
    if (result.spo2 < 0.0f) result.spo2 = 0.0f;

    result.valid = true;
    return result;
}