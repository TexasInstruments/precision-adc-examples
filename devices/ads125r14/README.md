# ADS125R14 Example (MSPM33C321A)

A demonstration platform for the TI **ADS125R14** 24-bit delta-sigma ADC, running on the **LP-MSPM33C321A** LaunchPad. The firmware gives you:

- a **register-level ADC driver** (`Driver/ADS125R1X.c`) for the ADS125R1x family (ADS125R11, ADS125R13, ADS125R14),
- a **UART command-line interface** for reading and writing ADC registers, sending commands and reading conversion data by hand,
- an **example application**, a weigh scale built on a resistive load cell (see [`Apps/example_README.md`](Apps/example_README.md)).

## Contents

- [Hardware](#hardware)
- [Project layout](#project-layout)
- [Building and running](#building-and-running)
- [Command-line interface](#command-line-interface)
- [ADC driver](#adc-driver)
- [Example application: weigh scale](#example-application-weigh-scale)
- [Peripheral configuration](#peripheral-configuration)
- [Known limitations](#known-limitations)

## Hardware

| Item | Detail |
|---|---|
| MCU | MSPM33C321A on the [LP-MSPM33C321A](https://www.ti.com/tool/LP-MSPM33C321A) LaunchPad |
| ADC | ADS125R14, connected over SPI plus the DRDY and RESET pins |
| Host connection | UART over the LaunchPad USB connection, 115200 baud |
| Debug | SWD (`DEBUGSS`) |

### Pin connections

These are the pins printed by the `help` command.

| Signal | MCU pin | Direction | Notes |
|---|---|---|---|
| SPI CSn | PB28 | MCU → ADC | Hardware chip select (`UC13_0` CS0) |
| SPI SCLK | PB31 | MCU → ADC | |
| SPI DIN | PB8 | MCU → ADC | MCU PICO to ADC data in |
| SPI DOUT | PB14 | ADC → MCU | MCU POCI from ADC data out |
| DRDYn | PC22 | ADC → MCU | Input, falling-edge interrupt |
| RESET | PC21 | MCU → ADC | Output, driven high by the `init` command |
| UART TX | PA10 | MCU → host | `UC1_0` |
| UART RX | PA11 | host → MCU | `UC1_0` |
| LED | PA0 | MCU output | Active low. On while a command runs |

The pin assignments come from `mspm33_Command_line.syscfg`. The generated values are in `Debug/ti_msp_dl_config.h`.

## Project layout

```
ADS125R14-Example/
├── Main.c                       Start-up, UART interrupt setup, command loop
├── mspm33_Command_line.syscfg   SysConfig: clocks, SPI, UART, GPIO
├── Driver/
│   ├── ADS125R1X.c / .h         ADS125R1x register-level driver
│   └── crc.c / .h               CRC-8 for the optional SPI CRC
├── Lib/
│   ├── SPI.c / .h               SPI transfer helpers
│   ├── GPIO.c / .h              Delay functions, DRDY wait and ISR
│   └── uart.c / .h              UART I/O, JSON output, RX line handling
├── user_interface/
│   ├── cmdline.c / .h           Command-line parser (argument splitting and dispatch)
│   └── commands.c               Command table and command handlers
├── Apps/
│   ├── example.c / .h           Weigh scale application
│   └── example_README.md        Weigh scale documentation
├── guide to bridge measurements/  Reference notes on bridge measurements
└── Debug/                       Build output and generated SysConfig files
```

## Building and running

1. Open the project in Code Composer Studio (or the Theia-based IDE) with the MSPM33 SDK (SysConfig is configured for `mspm33_sdk@1.03.00.01`).
2. Build the `Debug` configuration. The code is built with `tiarmclang`.
3. Load it on the LaunchPad and run.
4. Open a serial terminal on the LaunchPad's UART port at **115200 baud**. The terminal must send a carriage return or line feed to end a command.

On start-up the firmware prints a banner, the firmware ID, the pin connections and the command list.

**Note:** source files include each other with root-relative paths, for example `#include "/Lib/GPIO.h"`. The project root must be on the compiler's include path.

## Command-line interface

### Using the terminal

- Type a command and press Enter. Both `\r` and `\n` end a command.
- Arguments are separated by single spaces. Up to 30 arguments are accepted (`CMDLINE_MAX_ARGS`).
- Keep the whole line, including arguments, to **30 characters or fewer**. The receive buffer is `MAX_STR_LEN_RX` (32) bytes. A 31st character writes the terminator one byte past the end of the buffer, and longer input wraps and corrupts the line.
- Backspace is supported.
- Command names are **case-sensitive**. `CMD` and `TX_loop` are upper case, and the rest are lower case.
- Numeric arguments are **hexadecimal**. A `0x` prefix is optional (`0F` and `0x0F` are the same).
- The RX interrupt is re-enabled just before a command runs, so a long-running command (`TX_loop`, `example`) can be stopped by sending another line. Commands that finish quickly are not affected.
- While a command runs, LED1 (PA0) is on.

### Output format

Every response is a line of JSON. After each command the firmware echoes what you typed, runs the command, then reports its state.

```
> rreg 00
{"echo":"rreg 00"}
{"Value":["01"]}
{"state":"idle"}
```

| Output | Meaning |
|---|---|
| `{"echo":"<text>"}` | The command line as received |
| `{"Value":["XX"]}` | One byte, in hex (`rreg`, `init`) |
| `{"Value":["XXXXXXXX"]}` | One 32-bit value, in hex (`rdata`) |
| `{"interface_read":["XX","XX",...]}` | Bytes received on SPI (`spi`, `spi_`) |
| `{"id":{"name":"...","version":"..."}}` | Firmware information (`id`) |
| `{"error":"Bad command"}` | Unknown command |
| `{"error":"Too many arguments"}` | More than 30 arguments |
| `{"state":"idle"}` | The command has finished |

The `help` command and the example application print plain text rather than JSON.

### Commands

| Command | Arguments | Description |
|---|---|---|
| `help` | | Prints the pin connections and the command list |
| `id` | | Prints the firmware name and version as JSON |
| `init` | | Drives RESET high, runs `InitDevice()`, then prints every register: 11 from page 0, then 7 from page 1 |
| `CMD` | `<opcode>` | Sends a one-byte ADC command. Example: `CMD FE` sends `RESET` |
| `rreg` | `<addr>` | Reads one register on the currently selected page and prints it |
| `wreg` | `<addr> <value>` | Writes one register on the currently selected page |
| `rdata` | | Reads one conversion with the `RDATA` command and prints it as 8 hex digits |
| `spi` | `<b1> [b2] ...` | Sends bytes one at a time with `spiTransfer()` and prints the bytes received |
| `spi_` | `<b1> [b2] ...` | Sends all the bytes as a single SPI frame and prints the bytes received |
| `TX_loop` | | Sends `0x5A` on SPI repeatedly until another command line arrives. Useful for checking the SPI signals on a scope |
| `example` | | Runs the weigh scale application |

`Cmd_Mute` exists in `commands.c` but is not in the command table.

### ADC opcodes for `CMD`

| Opcode | Command | Opcode | Command |
|---|---|---|---|
| `00` | NOP | `F4` | SYSGCAL |
| `01` | RDATA | `FA` | PWDN |
| `03` | RDATAC | `FC` | SYNC |
| `0F` | SDATAC | `FD` | STANDBY |
| `F0` | SELFCAL | `FE` | RESET |
| `F1` | SELFOCAL | `FF` | WAKEUP |
| `F2` | SELFGCAL | `10`+addr | RREG (use `rreg`) |
| `F3` | SYSOCAL | `50`+addr | WREG (use `wreg`) |

`sendCommand()` adds the delay each opcode needs: 2 ms after `WAKEUP`, up to 100 ms waiting for DRDY after the calibration opcodes and `SYNC`, and 30 ms after `RESET`. Do not send `RREG` or `WREG` with `CMD`. Use `rreg` and `wreg` so the shadow registers stay correct.

### Register pages

The ADS125R1x register map has two pages, selected with `PAGE_PTR` (register `0x0F`, present on both pages).

| Page | Registers |
|---|---|
| 0 | `STATUS` (00), `MUX` (01), `ADCON` (02), `DRATE` (03), `IO` (04), `OFC0-2` (05-07), `FSC0-2` (08-0A) |
| 1 | `CONFIG0` (00), `CONFIG1` (01), `CONFIG2` (02), `CRC` (03), `STATUS1` (04), `DEV_ID` (05), `REV_ID` (06) |

There is no page command. Use `wreg` on `PAGE_PTR`:

```
wreg 0F 01        select page 1
rreg 05           read DEV_ID (0x14 for the ADS125R14)
wreg 0F 00        back to page 0
```

`rreg` and `wreg` use the page that the driver last selected, so reading an address that only exists on the other page returns the wrong register.

### Examples

```
init                  read and print all registers
rreg 00               read STATUS
wreg 02 27            set the PGA to gain 128 and keep the default CLK_OUT bits (ADCON, page 0)
rdata                 read one conversion
CMD F0                run a self calibration
spi_ 10 00 00         read register 0 as a raw frame
```

## ADC driver

`Driver/ADS125R1X.c` and `.h` provide:

| Function | Purpose |
|---|---|
| `InitDevice()` | Initializes the CRC code, waits 30 ms, then reads all registers on both pages into the shadow copy. Always returns 1. It does not check the device ID |
| `sendCommand(op)` | Sends a one-byte command with the delay the command needs |
| `selectRegisterPage(page)` | Writes `PAGE_PTR` if the page is not already selected |
| `regRead(addr)` | Reads one register. Returns true if the CRC check failed |
| `readRegs(addr, count)` | Reads consecutive registers in one frame |
| `regWrite(addr, value)` | Writes one register. Writing `PAGE_PTR` also changes the tracked page |
| `writeRegs(addr, count, data)` | Writes consecutive registers. **Does not add a CRC byte** |
| `getRegisterValue(page, addr)` | Returns the shadow copy of a register without touching the device |
| `dataRead_byCommand()` | Reads one conversion with `RDATA` |
| `dataRead_direct()` | Reads one conversion in `RDATAC` mode, entering that mode if needed |

Features:

- **Shadow registers.** `RegData[page][address]` holds the last value read or written. `getRegisterValue()` reads it. Flags that change in hardware (`STATUS.DRDY`, `STATUS1`) are out of date until you read them again.
- **Page tracking.** The driver follows `PAGE_PTR` and asserts if an address is invalid on the selected page.
- **RDATAC handling.** If the device is in continuous-read mode, the register and `RDATA` functions send `SDATAC` first.
- **Optional SPI CRC.** When `CONFIG1.S_CRC_EN` is set, a CRC byte is added to frames and the response CRC is checked. A failed check sets `g_CRC_ERROR`. The data is still returned, so check the flag. The CRC check is not valid when the `ORDER` bit (LSB-first output) is set.
- **Data format.** Results are sign-extended to 32 bits. This is two's complement in bipolar mode, so `0x007FFFFF` is positive full scale for the 24-bit format.

CRC settings (lookup table or bit-by-bit, CRC-8 or CRC-16, polynomial, seed) are in `Driver/crc.h`. The defaults are lookup table, CRC-8, polynomial `0x07`, seed `0xFF`.

The driver depends on these functions from `Lib`: `spiSendReceiveArrays()`, `delay_ms()`, and `waitForDRDYinterrupt()`.

## Example application: weigh scale

The `example` command runs a weigh scale on a 4-wire or 6-wire load cell, using ratiometric measurement on AIN0/AIN1 with a gain of 128. It calibrates the offset and span from the keyboard, then prints the weight until you send a command line.

The full description, configuration macros and caveats are in [`Apps/example_README.md`](Apps/example_README.md).

## Peripheral configuration

From `mspm33_Command_line.syscfg` and the generated `Debug/ti_msp_dl_config.h`:

| Item | Setting |
|---|---|
| CPU clock | 96 MHz (`CPUCLK_FREQ`) |
| UART (`UC1_0`) | 115200 baud, 24 MHz UART clock, RX interrupt on |
| SPI (`UC13_0`) | Controller, 1 Mbit/s, clock polarity 0, phase 1 (SPI mode 1), MSB first, hardware CS0 |
| DRDYn | PC22, input, interrupt on the falling edge (`GPIOC_INT_IRQn`) |
| RESET | PC21, output |
| LED | PA0, output |
| I2C (`UC13_1`) | Configured at 400 kHz on PC13/PC14, but **not used** by the firmware |

The command handler is interrupt driven: `UC1_0_IRQHandler` collects a line, and the main loop sleeps with `__WFI()` until a line is ready.

## Known limitations

- **Delay timing and clock speed.** `Lib/GPIO.c` computes delays and the DRDY timeout assuming a 31 MHz clock, `Driver/ADS125R1X.h` implies about 25 MHz, and `TX_loop` assumes 32 MHz, but SysConfig sets the CPU clock to 96 MHz. If `delay_cycles()` counts CPU clocks, every delay is about three times shorter than intended (for example, 30 ms is about 10 ms). Check this before relying on the timings.
- **DRDY timeout is approximate.** It counts loop iterations, not time. See the weigh scale README.
- **`spi` and `spi_` buffer size.** Both use 8-byte buffers, so pass at most 8 bytes. More overflows the buffer.
- **Command handler return values.** `Cmd_ADC_init` and `Cmd_CMD` do not return a value, which is undefined behavior because the parser uses the result.
- **`writeRegs()` and CRC.** Do not use `writeRegs()` when the SPI CRC is enabled. It sends no CRC byte. Use `regWrite()` for each register instead.
- **`init` drives RESET high, but nothing drives it low.** The firmware never pulses RESET. Use `CMD FE` for a software reset.
- **I2C is configured but unused.** It holds PC13 and PC14. Remove it from the SysConfig file if you do not need it.
- **Pin-list text in `help`** is hard-coded in `commands.c`. Update it if you change the SysConfig pin assignments.
