/*
 * Copyright (c) 2026, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef __EXAMPLE_H__
#define __EXAMPLE_H__

#include <stdbool.h>
#include <stdint.h>

/*
 * Weigh scale application: ADS125R14 + 4-wire (or 6-wire) resistive load cell.
 *
 * Hardware assumptions (ratiometric, TI "Basic Guide to Bridge Measurements" circuit 6.1 / 6.2):
 *   - Bridge excitation (VEXCITATION+/-) is the same source as the ADC reference (REFP/REFN)
 *     so the result is ΔR/R and independent of excitation drift/noise.
 *   - Bridge output VSIGNAL+ -> AIN0, VSIGNAL- -> AIN1 (bridge common-mode ≈ AVDD/2).
 */

/* ---- Load cell parameters (edit for the sensor in use) ---- */
#define SCALE_SENSITIVITY_UV_PER_V   2000u    // Rated output at full load, uV per V of excitation (2 mV/V)
#define SCALE_CAPACITY_G             2000u    // Rated capacity, grams (2 kg)

/* ---- ADC configuration ---- */
#define SCALE_PGA_SETTING            ADCON_PGA_128   // Largest gain whose range covers the load cell signal
#define SCALE_PGA_GAIN               128u            // Numeric value of SCALE_PGA_SETTING
#define SCALE_DRATE_SETTING          0x23u           // 10 SPS in mid-speed mode, sinc5 + averager (rejects 50/60 Hz)

/* ---- Calibration / filtering ---- */
#define SCALE_CAL_SAMPLES            16u      // Conversions averaged for scale offset and span calibration
#define SCALE_FILTER_SAMPLES         4u       // Moving-average length for the displayed weight
#define SCALE_CAL_WEIGHT_G           100u       // Known test weight for span calibration, grams (0 = skip, use nominal sensitivity)
#define SCALE_CAL_SETTLE_MS          10000u   // Time allowed to place the test weight before span calibration
#define SCALE_DISPLAY_STEP_DG        1u       // Display resolution in 0.1 g units (1 = 0.1 g, 10 = 1 g)
#define SCALE_STABLE_BAND_DG         5u       // Readings within this many 0.1 g are considered stable
#define SCALE_DRDY_TIMEOUT_MS        1000u    // Max wait for a conversion before reporting an error
#define SCALE_PRINT_EVERY_N          10       // print every 10 averaging cycles. 

/* Example() entry point (called by the "example" terminal command). Runs until a UART command arrives. */
void Example(void);

/* Building blocks, usable by other application code */
bool   Scale_Init(void);                       // Reset, verify ID and configure the ADC. Returns false on failure.
bool   Scale_CalibrateOffset(void);            // Scale offset calibration: store the current no-load code
bool   Scale_CalibrateSpan(uint32_t weight_g); // Gain calibration against a known weight (after Scale_CalibrateOffset)
bool   Scale_ReadCode(int32_t *code);          // One conversion (waits for DRDY)
double Scale_CodeToGrams(double code);         // Apply stored offset and gain: W = M * (code - B)

#endif //EXAMPLE_H