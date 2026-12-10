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

#include <stdio.h>
#include "/Lib/GPIO.h"
#include "/Lib/uart.h"
#include "/Driver/ADS125R1X.h"
#include "/Apps/example.h"

/*
 * Weigh scale application for the ADS125R14 and a resistive (strain gauge) load cell.
 *
 * Measurement technique (see "guide to bridge measurements/Bridge_Measurement_Summary.md"):
 *   - Ratiometric: the bridge excitation also drives REFP/REFN, so code ~ dR/R and does not
 *     depend on the excitation voltage (drift and noise cancel).
 *   - Differential measurement on AIN0 (VSIGNAL+) / AIN1 (VSIGNAL-), PGA = 128, input buffer on.
 *   - Low data rate (10 SPS, sinc5 + averager): low noise and 50/60 Hz notches.
 *   - Two-point calibration in ADC-code space:
 *         offset: B = average code with no load (scale offset)
 *         span  : M = W_cal / (code_cal - B)          [g / code]
 *         weight: W = M * (code - B)
 *     If no test weight is available, M is derived from the rated sensitivity (nominal, less accurate
 *     because of the sensitivity tolerance, e.g. +/-15 %).
 *
 * Code scaling (24-bit bipolar, FSR = +/-2*VREF/Gain):  code = (VIN / VREF) * Gain * 2^22
 */

#define ADC_CODE_MAX            ((int32_t)  0x007FFFFF)   // 24-bit bipolar full scale
#define ADC_CODE_MIN            ((int32_t) -0x00800000)
#define ADC_COUNTS_PER_GAIN     4194304.0                  // 2^22

extern volatile bool command_received;                     // set by the UART RX handler: stops the display loop

/* Calibration state */
static double g_offsetCode   = 0.0;     // B: ADC code at zero load
static double g_gramsPerCode = 0.0;     // M: grams per ADC code

/* Moving average for the displayed weight */
static double   g_filterBuf[SCALE_FILTER_SAMPLES];
static uint32_t g_filterIdx   = 0;
static uint32_t g_filterCount = 0;
uint32_t sinceLastPrint = 0;

static void print(const char *s)
{
    GUI_TransmitStringBlocking((char *) s);
}

/* Formats a value given in tenths (e.g. -125 -> "-12.5") */
static void formatTenths(char *out, size_t len, int32_t tenths)
{
    const char *sign = (tenths < 0) ? "-" : "";
    uint32_t mag = (uint32_t) ((tenths < 0) ? -tenths : tenths);
    snprintf(out, len, "%s%lu.%lu", sign, (unsigned long) (mag / 10u), (unsigned long) (mag % 10u));
}

/* Grams per ADC code from the rated sensitivity (ratiometric: VIN/VREF = sensitivity * load/capacity) */
static double nominalGramsPerCode(void)
{
    double fullScaleCodes = ((double) SCALE_SENSITIVITY_UV_PER_V / 1.0e6) * (double) SCALE_PGA_GAIN * ADC_COUNTS_PER_GAIN;
    return (double) SCALE_CAPACITY_G / fullScaleCodes;
}

/* Waits for DRDY and reads one conversion with the RDATA command. */
bool Scale_ReadCode(int32_t *code)
{
    if (!waitForDRDYinterrupt(SCALE_DRDY_TIMEOUT_MS))
    {
        return false;
    }
    *code = dataRead_byCommand();
    return true;
}

/* Averages 'n' consecutive conversions (noise reduces by sqrt(n)). Fails on timeout or ADC clipping. */
static bool averageCodes(uint32_t n, double *avg)
{
    double sum = 0.0;
    for (uint32_t i = 0; i < n; i++)
    {
        int32_t code;
        if (!Scale_ReadCode(&code))
        {
            return false;
        }
        if ((code >= ADC_CODE_MAX) || (code <= ADC_CODE_MIN))
        {
            return false;   // Input out of range: calibration data would be invalid
        }
        sum += (double) code;
    }
    *avg = sum / (double) n;
    return true;
}

bool Scale_Init(void)
{
    /* Reset puts the ADC in its default state (page 0, SDATAC, register defaults) */
    sendCommand(OPCODE_RESET);
    InitDevice();                                   // Reads all registers into the shadow copy

    /* Verify we are talking to an ADS125R14 */
    selectRegisterPage(REG_PAGE1);
    regRead(DEV_ID_ADDRESS);
    if (getRegisterValue(REG_PAGE1, DEV_ID_ADDRESS) != DEV_ID_ADS125R14)
    {
        char msg[48];
        snprintf(msg, sizeof(msg), "ERROR: unexpected DEV_ID 0x%02X\n", getRegisterValue(REG_PAGE1, DEV_ID_ADDRESS));
        print(msg);
        selectRegisterPage(REG_PAGE0);
        return false;
    }

    /* Page 1: 24-bit, bipolar, mid-speed mode, sinc5 + averager, autozero off.
     * CONFIG1 (clock source, CRC) is left at its reset value. */
    regWrite(CONFIG0_ADDRESS, CONFIG0_AZERO_EN_OFF | CONFIG0_RANGE_BIPOLAR | CONFIG0_FORMAT_24BIT |
                              CONFIG0_MODE_MID_SPEED | CONFIG0_FILTER_SINC5);
    selectRegisterPage(REG_PAGE0);

    /* Page 0: input buffer on, bridge on AIN0/AIN1, gain 128, 10 SPS */
    regWrite(STATUS_ADDRESS, STATUS_BUFEN_ENABLED);
    regWrite(MUX_ADDRESS,    MUX_PSEL_AIN0 | MUX_NSEL_AIN1);
    regWrite(ADCON_ADDRESS,  ADCON_CLK_OUT_OFF | ADCON_SDCS_OFF | SCALE_PGA_SETTING);
    regWrite(DRATE_ADDRESS,  SCALE_DRATE_SETTING);

    /* Remove the ADC's own offset and gain error for this gain/data rate.
     * sendCommand() waits for DRDY after the calibration opcode. */
    sendCommand(OPCODE_SELFCAL);

    /* Nominal calibration until the user calibrates */
    g_offsetCode   = 0.0;
    g_gramsPerCode = nominalGramsPerCode();
    g_filterIdx    = 0;
    g_filterCount  = 0;

    return true;
}

/* Scale offset calibration: average the no-load code */
bool Scale_CalibrateOffset(void)
{
    double avg;
    if (!averageCodes(SCALE_CAL_SAMPLES, &avg))
    {
        return false;
    }
    g_offsetCode  = avg;
    g_filterIdx   = 0;
    g_filterCount = 0;
    return true;
}

/* Gain calibration: apply a known weight (>= ~80 % of the working range is best), after Scale_CalibrateOffset() */
bool Scale_CalibrateSpan(uint32_t weight_g)
{
    double avg;
    if ((weight_g == 0u) || !averageCodes(SCALE_CAL_SAMPLES, &avg))
    {
        return false;
    }

    double delta = avg - g_offsetCode;
    if (delta < 1.0)                                // Weight not present or wrong polarity: M would be meaningless
    {
        return false;
    }

    g_gramsPerCode = (double) weight_g / delta;     // M = W_cal / (ADC_cal - B)
    g_filterIdx    = 0;
    g_filterCount  = 0;
    return true;
}

double Scale_CodeToGrams(double code)
{
    return g_gramsPerCode * (code - g_offsetCode);  // W = M * (code - B)
}

/* Moving average of the last SCALE_FILTER_SAMPLES weights. Returns the average and the peak-to-peak spread. */
static double filterWeight(double grams, double *spread)
{
    g_filterBuf[g_filterIdx] = grams;
    g_filterIdx = (g_filterIdx + 1u) % SCALE_FILTER_SAMPLES;
    if (g_filterCount < SCALE_FILTER_SAMPLES)
    {
        g_filterCount++;
    }

    double sum = 0.0, lo = g_filterBuf[0], hi = g_filterBuf[0];
    for (uint32_t i = 0; i < g_filterCount; i++)
    {
        double v = g_filterBuf[i];
        sum += v;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    *spread = hi - lo;
    return sum / (double) g_filterCount;
}

void Example(void)
{
    char msg[96];

    print("\n---- ADS125R14 weigh scale ----\n");

    if (!Scale_Init())
    {
        print("ERROR: ADC initialization failed\n");
        return;
    }

    /* 1. Scale offset */
    print("Scale offset: remove all weight from the scale.\n");
    print("Enter any key to begin scale offset calibration...\n");
    waitForAnyKey();
    
    if (!Scale_CalibrateOffset())
    {
        print("ERROR: scale offset calibration failed (no conversion data or input out of range)\n");
        return;
    }
    snprintf(msg, sizeof(msg), "Scale offset done. Offset code = %ld\n", (long) g_offsetCode);
    print(msg);

    /* 2. Span calibration with a known weight */
    snprintf(msg, sizeof(msg), "Place %lu g test weight on the scale \nand wait (%lu s) to settle...\n",
                 (unsigned long) SCALE_CAL_WEIGHT_G, (unsigned long) (SCALE_CAL_SETTLE_MS / 1000u));
        print(msg);
    print("Enter any key to continue...\n");
    waitForAnyKey();
       

        if (Scale_CalibrateSpan(SCALE_CAL_WEIGHT_G))
        {
            print("Span calibration done.\n");
        }
        else
        {
            print("WARNING: span calibration failed - using nominal sensitivity\n");
        }
    
  

    /* 3. Measure and display until a UART command arrives */
    print("Weighing (send any command to stop)...\n");
    command_received = false;
    while (command_received == false)
    {
        int32_t code;
        if (!Scale_ReadCode(&code))
        {
            print("ERROR: conversion timeout\n");
            continue;
        }

        if ((code >= ADC_CODE_MAX) || (code <= ADC_CODE_MIN))
        {
            print("OVERLOAD (ADC input out of range)\n");
            continue;
        }

        double spread;
        double grams = filterWeight(Scale_CodeToGrams((double) code), &spread);

        /* Round to the display resolution (in tenths of a gram) */
        double tenths = grams * 10.0;
        int32_t dg = (int32_t) ((tenths < 0.0) ? (tenths - 0.5) : (tenths + 0.5));
        dg = (dg / (int32_t) SCALE_DISPLAY_STEP_DG) * (int32_t) SCALE_DISPLAY_STEP_DG;

        bool stable = (g_filterCount == SCALE_FILTER_SAMPLES) && ((spread * 10.0) <= (double) SCALE_STABLE_BAND_DG);
        bool over   = grams > ((double) SCALE_CAPACITY_G * 1.5);       // Safe overload is typically 150 % of capacity

        char num[24];
        formatTenths(num, sizeof(num), dg);
        snprintf(msg, sizeof(msg), "W = %s g %s%s\n", num, stable ? "[stable]" : "", over ? " [OVER CAPACITY]" : "");
        
        
                /* Print only every Nth result */
        if (++sinceLastPrint >= SCALE_PRINT_EVERY_N)
        {
             print(msg);
             sinceLastPrint = 0;

        }
           
    }
}
