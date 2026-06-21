# ESP32 ADC Integration Architecture

## Objective
Our goal is to utilize the ESP32 internal ADC alongside the analog multiplexer to validate our transmissive LED driver, analog front end, ambient subtraction, GUI waveform path, and SpO₂ algorithms. We architected this plan to keep the optical channel running continuously, treating the PTAT and other muxed analog nodes as slow, asynchronous side-reads rather than relying on disruptive mode switches.

## Channel Mapping
- `MUX channel 1`: Primary PPG / analog front-end output
- `MUX channel 2`: Reserved for alternate conditioned waveform or BPM tap
- `MUX channel 3`: PTAT temperature reference
- `MUX channel 4`: Reserved analog debug node
- `ADC_BAT`: Battery monitor on an independent ADC pin (bypassing the mux)

## Core Timing Model
Our LED driver operates on a strict 8-phase deterministic frame:

1. Phase `0`: All off, start-of-frame idle
2. Phase `1`: Red read window
3. Phase `2`: All off settle before ambient 1
4. Phase `3`: Ambient 1 read window
5. Phase `4`: IR settle
6. Phase `5`: IR read window
7. Phase `6`: All off settle before ambient 2
8. Phase `7`: Ambient 2 read window

With our parameters set to `settleTimeUS = 2000` and `readTimeUS = 500`, a single frame calculates to:
- `4 x 2000 µs` settle windows = `8000 µs`
- `4 x 500 µs` read windows = `2000 µs`
- Total frame time = `10,000 µs` (10 ms)
- Effective PPG frame rate = `~100 Hz`

This provides an optimal sampling rate for our oversampled pulse oximetry pipeline.

## Acquisition Strategy

### Primary PPG Path
We designed the PPG path to retain ownership of the multiplexer for the vast majority of execution time. During each frame, we execute the following sequence:

- Phase `1`: Accumulate `Red + Ambient`
- Phase `3`: Accumulate `Ambient 1`
- Phase `5`: Accumulate `IR + Ambient`
- Phase `7`: Accumulate `Ambient 2`

When the driver completes the cycle and returns to Phase `0`, we compute the true optical signals:
- `trueRed = avg(Red + Ambient) - avg(Ambient 1)`
- `trueIR = avg(IR + Ambient) - avg(Ambient 2)`

Following this, we clamp any negative values to zero, push `trueRed` and `trueIR` into our `oxygenAddSample()` array, and decimate `trueIR` to feed the OLED GUI waveform buffer.

## Multiplexer Switching Rationale
We deliberately avoided implementing a long toggle between the PPG and PTAT channels. A multi-second switch breaks continuity, causing:
- Gaps in the oxygen calculation buffer rather than a steady waveform
- Unreliable BPM timing and peak detection
- A frozen or discontinuous OLED waveform
- Loss of frame-to-frame integrity in the LED state machine

Instead, we keep Channel 1 active continuously and only steal a brief, asynchronous read from Channel 3 when telemetry is required.

## Slow Analog Reads
Because the PTAT and battery voltages are slow-moving signals, they do not require continuous ADC tracking. Our implementation follows this logic:
- Every `500 ms`, the system marks PTAT as due.
- We wait for `Phase 0` to ensure optical boundaries are strictly respected.
- We briefly switch the mux to the PTAT channel.
- We capture a short oversampled burst.
- We read the battery via `ADC_BAT` during this same service window.
- We switch the mux back to the PPG channel.
- We reset the LED frame to guarantee the next optical cycle starts cleanly.

This architecture introduces only a micro-interruption to the PPG stream rather than a multi-second blind spot.

## Module Responsibilities

### `LEDDriver.h`
- Owns optical excitation timing.
- Defines exact read windows.
- Restarts from Phase `0` following any non-PPG service burst.

### `main.ino`
- Manages mux routing and ADC reads.
- Handles oversampling accumulators and ambient subtraction calculations.
- Schedules slow telemetry reads strictly at safe frame boundaries.
- Feeds the OLED GUI with the recovered IR waveform.

### `oxygen.cpp`
- Stores completed Red/IR frame samples.
- Extracts `DC` baseline using a rolling mean.
- Extracts `AC` component via RMS around the mean.
- Computes the ratio-of-ratios and applies our polynomial calibration curve.

### `gui.h`
- Renders live `SpO₂`, `BPM`, `Temp`, and battery metrics.
- Plots the decimated `trueIR` waveform.

## Buffer & Latency
Our `oxygen.cpp` pipeline utilizes a `BUFFER_SIZE` of `400`. At our `~100 Hz` frame rate, this requires approximately 4 seconds to fill the primary buffer, meaning the first valid SpO₂ estimate appears after a 4-second initialization period. This latency is perfectly acceptable for our real-time tracking requirements.

## System Validation Procedures

### 1. Oversampling Verification
We monitor the per-window sample counts to verify hardware timing constraints. We successfully validated that we achieve multiple ADC reads within each 500 µs window, successfully leveraging the operational speed of the ESP32 ADC.

### 2. Ambient Rejection Testing
By plotting `trueIR` and `trueRed` while introducing dynamic ambient light into the sensor environment, we verified our subtraction algorithm. While the baseline shifts slightly, the pulse waveform remains highly visible, and ambient-only interference is drastically reduced compared to raw optical reads.

### 3. AC/DC Sanity Checks
We routinely inspect the isolated DC (`dcRed`, `dcIR`) and AC (`acRed`, `acIR`) components, along with the final ratio. We confirmed that the DC baseline stays comfortably above zero, the AC component represents a valid physiological pulse, and the computed ratio tracks realistically with dynamic finger placement and contact pressure.

### 4. Telemetry Intrusion Verification
With PTAT queries executing every 500 ms, we confirmed that the primary PPG waveform does not collapse, SpO₂ computations continue seamlessly, and thermal/battery metrics refresh accurately without corrupting the active optical buffer.