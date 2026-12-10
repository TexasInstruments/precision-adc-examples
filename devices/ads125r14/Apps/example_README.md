# ADS125R14 Weigh Scale Example

`Apps/example.c` and `Apps/example.h` implement a weigh scale on top of the ADS125R14 24-bit delta-sigma ADC and a resistive (strain gauge) load cell. The measurement technique follows TI's *A Basic Guide to Bridge Measurements*. A summary of it is in `guide to bridge measurements/Bridge_Measurement_Summary.md`.

**Status:** the code is compile-checked with `tiarmclang -Wall`. The any-key prompts have been confirmed working on the target. Measurement accuracy, noise and the data rate have not been characterized (see [Known caveats](#known-caveats)).

## Running it

The terminal application runs the `example` command, which calls `Example()` (`user_interface/commands.c`, `Cmd_example_app`). The flow is:

1. Initialize and configure the ADC.
2. Wait for any key, then run the scale offset calibration (no load).
3. Wait for any key, then run the span calibration (known test weight).
4. Weigh continuously until a full command line (text plus Enter) arrives on the UART.

Output on the terminal looks like this:

```
---- ADS125R14 weigh scale ----
Scale offset: remove all weight from the scale.
Enter any key to begin scale offset calibration...
Scale offset done. Offset code = 12345
Place 100 g test weight on the scale
and wait (10 s) to settle...
Enter any key to continue...
Span calibration done.
Weighing (send any command to stop)...
W = 100.1 g
W = 100.0 g [stable]
```

The prompts for steps 2 and 3 accept **any single keystroke**, with no Enter needed. The key is consumed and is not passed to the command parser.

## Hardware assumptions

| Item | Assumption |
|---|---|
| Bridge output | VSIGNAL+ → AIN0, VSIGNAL− → AIN1 |
| Excitation | The bridge excitation also drives REFP/REFN, so the measurement is **ratiometric** |
| Bridge common-mode | About AVDD/2, which suits the PGA |
| Interface | SPI plus the DRDY pin (GPIOC.22 in the generated config) |

If your board is wired differently, the MUX setting in `Scale_Init()` and the code scaling below must change.

### Wiring to the LaunchPad

| ADC signal | MCU pin |
|---|---|
| SPI CSn | PB28 |
| SPI SCLK | PB31 |
| SPI DIN (data into the ADC) | PB8 |
| SPI DOUT (data out of the ADC) | PB14 |
| DRDYn | PC22 |
| RESET | PC21 |

The serial terminal runs at 115200 baud on the LaunchPad's UART (PA10 TX, PA11 RX). These pins come from `mspm33_Command_line.syscfg`. The full pin list is in the project `README.md`.

## How the measurement works

### Ratiometric conversion

The ADC compares the bridge output to its reference. Because the same source excites the bridge and provides the reference, excitation drift and noise cancel:

```
code = (VIN / VREF) * Gain * 2^22      (24-bit bipolar, FSR = ±2·VREF/Gain)
VIN/VREF = sensitivity * (load / capacity)
```

So the code depends only on ΔR/R, which is proportional to the load.

### ADC configuration (`Scale_Init`)

| Register | Setting | Why |
|---|---|---|
| `CONFIG0` (page 1) | 24-bit, bipolar, mid-speed, sinc5 + averager, autozero off | Low-noise filter, full resolution |
| `STATUS` | `BUFEN` = 1 | Input buffer on, so the ADC does not load the bridge |
| `MUX` | AIN0 / AIN1 | Bridge output |
| `ADCON` | PGA = 128 | Largest gain whose range (±78 mV at VREF = 5 V) covers the 10 mV bridge signal (2 mV/V at 5 V) |
| `DRATE` | `0x23` | 10 SPS in mid-speed mode. Low noise, and the sinc notches fall at the data rate and its multiples, so 10 SPS rejects 50 Hz and 60 Hz |
| `CONFIG1` | reset value | Clock source and divider are not changed. See the caveats below |

After the registers are written, `OPCODE_SELFCAL` runs. It removes the ADC's own offset and gain error at this gain and data rate.

`Scale_Init()` first sends `RESET`, runs `InitDevice()`, and reads `DEV_ID` from page 1. It returns `false` if the ID is not `DEV_ID_ADS125R14`.

### Reading data (`Scale_ReadCode`)

1. `waitForDRDYinterrupt(SCALE_DRDY_TIMEOUT_MS)` waits for DRDY to go low. It returns `false` if the wait times out.
2. `dataRead_byCommand()` sends `RDATA` and returns the sign-extended 24-bit code.

Codes at `0x7FFFFF` or `0x800000` mean the input is out of range. They are rejected during calibration and shown as `OVERLOAD` while weighing.

### Calibration

Calibration is done in ADC-code space, as the guide recommends.

| Step | Function | Computation |
|---|---|---|
| Scale offset | `Scale_CalibrateOffset()` | `B` = average of `SCALE_CAL_SAMPLES` (16) no-load codes |
| Span (gain) | `Scale_CalibrateSpan(weight_g)` | `M = W_cal / (code_cal − B)` in g/code, with a known weight on the scale |
| Convert | `Scale_CodeToGrams(code)` | `W = M · (code − B)` |

Averaging 16 samples reduces the noise by √16 = 4.

Until the span calibration succeeds, `M` comes from the rated sensitivity:

```
M = capacity / (sensitivity * Gain * 2^22)
```

This is only as accurate as the sensor's sensitivity tolerance. The guide's example load cell is ±15 %. A real test weight is much better, and about 80 % of the working range or more is recommended.

`Scale_CalibrateSpan()` fails if the weight is 0, a conversion times out, the ADC clips, or the average rises by less than 1 code above the scale offset. That last check catches a missing weight or reversed polarity. On failure the program prints a warning and keeps using the nominal `M`.

The span step always prompts. It does not skip when `SCALE_CAL_WEIGHT_G` is 0. In that case the calibration fails and the nominal sensitivity is used.

### Any-key prompts (`waitForAnyKey`)

`waitForAnyKey()` is in `Lib/uart.c`. The normal UART path only reports a complete line (text plus Enter), so a single keystroke would never be seen. This function reads the receive FIFO directly:

1. Disable the RX interrupt, so the byte is not fed to the command-line parser.
2. Drain anything already buffered (for example the Enter that started the `example` command).
3. Wait for a fresh keystroke.
4. Wait 5 ms and drain again, to remove trailing bytes such as the `\n` of a `\r\n` pair.
5. Clear the RX interrupt flag (`DL_UART_Main_clearInterruptStatus`) and the NVIC pending bit.
6. Re-enable the RX interrupt.

Step 5 matters. The keystroke sets the RX interrupt flag, and disabling the interrupt does not clear it. If the flag is left set, re-enabling the interrupt runs the ISR with an empty FIFO, and the blocking read in the ISR swallows the next keystroke. That was the "key has to be entered twice" bug.

### Weighing loop (`Example`)

`command_received` is cleared first. Each pass of the loop then does the following:

1. Reads a code. A timeout prints an error and retries.
2. Rejects clipped codes with `OVERLOAD`.
3. Converts to grams and runs a moving average over the last `SCALE_FILTER_SAMPLES` (4) conversions. At 10 SPS that window is about 0.4 s.
4. Marks the reading `[stable]` when the peak-to-peak spread over the window is within `SCALE_STABLE_BAND_DG` (0.5 g).
5. Adds `[OVER CAPACITY]` above 150 % of `SCALE_CAPACITY_G`.
6. Rounds to `SCALE_DISPLAY_STEP_DG`, and prints the line once every `SCALE_PRINT_EVERY_N` conversions.

Every conversion goes through the filter. Only the printing is thinned out. The loop ends when a full command line arrives on the UART, and that is checked after each conversion.

Weights are printed with integer arithmetic on tenths of a gram (`formatTenths`), so no floating-point `printf` support is needed.

## Configuration (`example.h`)

| Macro | Default | Meaning |
|---|---|---|
| `SCALE_SENSITIVITY_UV_PER_V` | 2000 | Rated output at full load, µV per volt of excitation (2 mV/V) |
| `SCALE_CAPACITY_G` | 2000 | Rated capacity in grams |
| `SCALE_PGA_SETTING` / `SCALE_PGA_GAIN` | `ADCON_PGA_128` / 128 | PGA register value and its numeric gain. Keep them consistent |
| `SCALE_DRATE_SETTING` | `0x23` | `DRATE` register. Must be valid for the chosen filter and speed mode |
| `SCALE_CAL_SAMPLES` | 16 | Conversions averaged for scale offset and span |
| `SCALE_FILTER_SAMPLES` | 4 | Moving-average length for the displayed weight |
| `SCALE_CAL_WEIGHT_G` | 100 | Test weight for span calibration, in grams |
| `SCALE_CAL_SETTLE_MS` | 10000 | Only used in the prompt text ("wait N s to settle"). The program waits for a keypress, not for this time |
| `SCALE_DISPLAY_STEP_DG` | 1 | Display step in 0.1 g (10 = 1 g) |
| `SCALE_STABLE_BAND_DG` | 5 | Stability band in 0.1 g |
| `SCALE_DRDY_TIMEOUT_MS` | 1000 | Maximum wait for a conversion |
| `SCALE_PRINT_EVERY_N` | 10 | Print one result per N conversions |

### Choosing the gain

Pick the largest PGA gain whose full-scale range, ±2·VREF/Gain, exceeds the maximum bridge output. The maximum output is the excitation voltage times the sensitivity. With 5 V excitation and 2 mV/V that is 10 mV, so gain 128 (±78 mV at VREF = 5 V) works. If you use a different excitation, sensitivity or reference, recheck this. Also keep the bridge common-mode inside the PGA input range for the chosen gain.

### Choosing the test weight

The span calibration scales a measured difference, so any offset or noise error in that measurement is amplified. The guide recommends a test weight of about 80 % of the working range or more. A 100 g weight on a 2 kg cell is 5 % of capacity, which gives about 0.5 mV of signal at 5 V. That works, but expect a less accurate span than with a larger weight.

### Adapting to a different load cell

1. Set `SCALE_SENSITIVITY_UV_PER_V` and `SCALE_CAPACITY_G` from the load cell data sheet. For example, a 1 mV/V, 5 kg cell is `1000` and `5000`.
2. Check the gain. The full-scale signal is the excitation voltage times the sensitivity, and it must stay below ±2·VREF/Gain. Change `SCALE_PGA_SETTING` and `SCALE_PGA_GAIN` together.
3. Set `SCALE_CAL_WEIGHT_G` to a weight you own, ideally about 80 % of the capacity or more.
4. Check `SCALE_DRATE_SETTING`. It is only valid for the filter and speed mode that `Scale_Init()` selects.
5. Rebuild, then run the `example` command and calibrate.

## Messages

| Message | Meaning |
|---|---|
| `ERROR: unexpected DEV_ID 0x..` | `DEV_ID` on page 1 is not `0x14`, so the ADC did not answer or is a different part. Check the SPI wiring, power and RESET |
| `ERROR: ADC initialization failed` | `Scale_Init()` returned `false`. It follows the message above |
| `ERROR: scale offset calibration failed ...` | A conversion timed out, or the input was out of range while averaging. The program returns to the command prompt |
| `WARNING: span calibration failed - using nominal sensitivity` | The weight was 0, a conversion timed out, the ADC clipped, or the signal rose by less than 1 code. The rated sensitivity is used instead |
| `ERROR: conversion timeout` | No DRDY within `SCALE_DRDY_TIMEOUT_MS`. Check DRDY wiring and the clock. This repeats every pass until DRDY returns |
| `OVERLOAD (ADC input out of range)` | The code hit full scale. Check the bridge wiring and the gain. This is printed on every conversion, not thinned out |
| `W = 12.3 g` | The weight, filtered and rounded to `SCALE_DISPLAY_STEP_DG` |
| `[stable]` | The last `SCALE_FILTER_SAMPLES` readings are within `SCALE_STABLE_BAND_DG` of each other |
| `[OVER CAPACITY]` | The weight is above 150 % of `SCALE_CAPACITY_G` |

## Troubleshooting

| Symptom | Things to check |
|---|---|
| `unexpected DEV_ID` | SPI wiring and mode (the ADC needs mode 1), CS, power and RESET. Try `init` or `rreg` from the terminal to see what the ADC returns |
| Constant timeouts | DRDY wiring (PC22), and that the ADC's clock source is running. The ADS125R14 may need a crystal or external clock depending on `CONFIG1` |
| Weight drifts or is noisy | Let the load cell warm up, check the excitation and reference are the same source, and keep the cable away from noise. Increase `SCALE_FILTER_SAMPLES` |
| Weight is wrong by a constant factor | Redo the span calibration with a known weight. Check that `SCALE_SENSITIVITY_UV_PER_V` and `SCALE_CAPACITY_G` match the cell |
| Weight reads negative with load | The bridge signal polarity is reversed. Swap VSIGNAL+ and VSIGNAL−, or swap `MUX_PSEL`/`MUX_NSEL` in `Scale_Init()` |
| Span calibration always fails | The weight is not on the scale, or the polarity is reversed (see above). The signal must rise by at least 1 code |
| Terminal shows nothing | 115200 baud, correct COM port, and that the terminal sends Enter as `\r` or `\n` |

## Public API

| Function | Purpose |
|---|---|
| `Example()` | Full demo: init, scale offset, span calibration, weigh until a UART command |
| `Scale_Init()` | Reset, verify ID, configure the ADC, self-calibrate. Returns `false` on failure |
| `Scale_CalibrateOffset()` | Scale offset calibration |
| `Scale_CalibrateSpan(weight_g)` | Gain calibration against a known weight |
| `Scale_ReadCode(&code)` | One conversion, waiting for DRDY. Returns `false` on timeout |
| `Scale_CodeToGrams(code)` | Applies the stored offset and gain |
| `waitForAnyKey()` | Blocks until a keystroke (`Lib/uart.c`) |

## Interrupts and the support code

The example relies on these pieces outside `example.c`:

| Item | Location | Role |
|---|---|---|
| `GPIOC_IRQHandler` | `Lib/GPIO.c` | DRDY ISR. Overrides the weak vector in the M33 startup file. Sets `flag_nDRDY_INTERRUPT` and disables the pin interrupt |
| `waitForDRDYinterrupt()` | `Lib/GPIO.c` | Clears and arms the DRDY pin interrupt on `GPIOC`, then waits for the flag or the timeout. Returns the flag |
| `NVIC_EnableIRQ(GPIO_INT_IRQN)` | `Main.c` | Enables the GPIOC interrupt line in the NVIC |
| `waitForAnyKey()` | `Lib/uart.c` | Any-key prompt (see above) |
| `UART_INST_IRQHandler` | `Lib/uart.c` | UART RX ISR. Collects a line and sets `command_received` when Enter arrives |
| `spiSendReceiveArrays()` | `Lib/SPI.c` | SPI transport used by the driver |
| `command_received` | `Main.c` | Set by the UART RX handler when a full line arrives. Stops the weighing loop |

## Known caveats

- **Clock configuration.** `CONFIG1` is left at its reset value. The 10 SPS data rate assumes the modulator runs at 1.92 MHz in mid-speed mode. Check the clock source and `CLK_DIV` against your board.
- **DRDY timeout is approximate.** `waitForDRDYinterrupt()` counts loop iterations assuming about 31 MHz. Each iteration takes more than one cycle, so the real timeout is longer than `timeout_ms`. It still ends, but it is a rough limit.
- **Delay timing and the CPU clock.** `delay_ms()` and `delay_us()` in `Lib/GPIO.c` also assume about 31 MHz, but SysConfig sets the CPU clock to 96 MHz. If `delay_cycles()` counts CPU clocks, the 5 ms in `waitForAnyKey()` and the 30 ms and 2 ms waits in the driver are about three times shorter than intended. Check this on the target.
- **Each read waits for a new DRDY edge.** `waitForDRDYinterrupt()` clears the pin interrupt and waits for the next falling edge. A conversion that finished before the call is not seen, so each read takes up to one full conversion period (about 100 ms at 10 SPS). Reading the result must finish before the next edge, which is easy at 10 SPS.
- **Driver ignores the DRDY result.** `sendCommand()` in `Driver/ADS125R1X.c` waits on DRDY after `SELFCAL` and the other calibration opcodes and does not check whether the wait timed out. A missing DRDY there is silent.
- **Print counter is global.** `sinceLastPrint` is not reset when `Example()` starts, so a second run begins with whatever count the first run left. The first line of the second run can appear early.
- **Settle time.** The program does not wait `SCALE_CAL_SETTLE_MS` before the span calibration. It starts as soon as a key is pressed. Let the weight settle before pressing.
- **Stopping.** The prompts accept one keystroke, but stopping the weighing loop needs a full command line (text plus Enter).
- **Not handled:** temperature drift, creep, hysteresis and non-linearity of the load cell. These cannot be calibrated out with the two-point method and have to be budgeted. See the guide summary.
- **Lead resistance.** With a 4-wire bridge, lead resistance in the excitation wires causes a gain error. The span calibration with a test weight removes it for a fixed setup, and a 6-wire connection avoids it.
- **Unverified numbers.** The data rate, noise and settling time come from the data sheet tables, not from measurements on this hardware.
