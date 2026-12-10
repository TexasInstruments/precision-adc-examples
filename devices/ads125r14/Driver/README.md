# ADS125R1x Driver

`ADS125R1X.c` and `ADS125R1X.h` are a register-level SPI driver for the ADS125R1x family of 24-bit delta-sigma ADCs (ADS125R11, ADS125R13, ADS125R14). `crc.c` and `crc.h` provide the CRC-8 used by the optional SPI CRC.

The driver does not configure any ADC feature for you. It gives you safe access to the registers, the commands and the conversion data, and keeps a copy of every register. The weigh scale in `Apps/` is an example of how to use it.

## Contents

- [Files](#files)
- [Dependencies](#dependencies)
- [Quick start](#quick-start)
- [Register pages](#register-pages)
- [API](#api)
- [Commands (opcodes)](#commands-opcodes)
- [Register summary](#register-summary)
- [Header macros](#header-macros)
- [How it works](#how-it-works)
- [SPI CRC](#spi-crc)
- [Reading conversion data](#reading-conversion-data)
- [Porting](#porting)
- [Known limitations](#known-limitations)

## Files

| File | Contents |
|---|---|
| `ADS125R1X.h` | Opcodes, register addresses, default values, field masks and field values, function prototypes, and the `IS_...` check macros |
| `ADS125R1X.c` | The driver functions and the shadow register copy |
| `crc.h` / `crc.c` | CRC configuration and calculation (lookup table or bit by bit, CRC-8 or CRC-16) |

## Dependencies

The driver has no MCU-specific code. It needs three functions from the `Lib` layer:

| Function | Header | Used for |
|---|---|---|
| `spiSendReceiveArrays(tx, rx, length)` | `Lib/SPI.h` | One full-duplex SPI frame. Chip select must stay low for the whole frame |
| `delay_ms(ms)` | `Lib/GPIO.h` | Start-up, reset and wake-up delays |
| `waitForDRDYinterrupt(timeout_ms)` | `Lib/GPIO.h` | Waiting for DRDY after calibration commands and `SYNC` |

The source files include these with root-relative paths such as `#include "/Lib/SPI.h"`, so the project root must be on the include path.

## Quick start

```c
#include "/Driver/ADS125R1X.h"

InitDevice();                                   // read every register into the shadow copy

selectRegisterPage(REG_PAGE1);
regRead(DEV_ID_ADDRESS);                        // check the part
if (getRegisterValue(REG_PAGE1, DEV_ID_ADDRESS) != DEV_ID_ADS125R14) { /* wrong part */ }

regWrite(CONFIG0_ADDRESS, CONFIG0_FORMAT_24BIT | CONFIG0_MODE_MID_SPEED | CONFIG0_FILTER_SINC5);
selectRegisterPage(REG_PAGE0);
regWrite(MUX_ADDRESS,   MUX_PSEL_AIN0 | MUX_NSEL_AIN1);
regWrite(ADCON_ADDRESS, ADCON_PGA_128);

sendCommand(OPCODE_SELFCAL);                    // waits for DRDY

if (waitForDRDYinterrupt(1000)) {
    int32_t code = dataRead_byCommand();        // sign-extended result
}
```

## Register pages

The register map is split into two pages of 16 addresses. `PAGE_PTR` (address `0x0F`) selects the page and is present on both pages. The driver keeps track of the selected page in a private variable, `currentPage`.

| Page | Registers | Count |
|---|---|---|
| 0 | `STATUS`, `MUX`, `ADCON`, `DRATE`, `IO`, `OFC0-2`, `FSC0-2` (addresses 0x00-0x0A) | `NUM_REGISTERS_PAGE0` = 11 |
| 1 | `CONFIG0`, `CONFIG1`, `CONFIG2`, `CRC`, `STATUS1`, `DEV_ID`, `REV_ID` (addresses 0x00-0x06) | `NUM_REGISTERS_PAGE1` = 7 |

Every register function acts on the **currently selected page**. The same address means a different register on each page (for example `0x01` is `MUX` on page 0 and `CONFIG1` on page 1), so select the page first. `regRead()` and `regWrite()` assert if the address is reserved on the selected page. `PAGE_PTR` is always valid.

`InitDevice()` leaves page 0 selected. `sendCommand(OPCODE_RESET)` also returns the driver to page 0, which matches the device.

## API

| Function | Description |
|---|---|
| `uint8_t InitDevice(void)` | Initializes the CRC code, waits 30 ms, reads all registers on both pages, and leaves page 0 selected. Always returns 1. It does not check the device ID |
| `void sendCommand(uint8_t op_code)` | Sends a one-byte command, then does what that command needs (see below) |
| `void selectRegisterPage(regPage page)` | Writes `PAGE_PTR`. Does nothing if the page is already selected |
| `bool regRead(uint8_t regnum)` | Reads one register into the shadow copy. Returns true if the CRC check failed |
| `bool readRegs(uint8_t regnum, uint8_t count)` | Reads `count` consecutive registers in one frame. Returns true if the CRC check failed. Does not include `PAGE_PTR` |
| `void regWrite(uint8_t regnum, uint8_t regValue)` | Writes one register. Writing `PAGE_PTR` updates the tracked page |
| `void writeRegs(uint8_t regnum, uint8_t count, uint8_t *data)` | Writes consecutive registers in one frame. **Adds no CRC byte** |
| `uint8_t getRegisterValue(regPage page, uint8_t address)` | Returns the shadow copy. Does not touch the device |
| `int32_t dataRead_byCommand(void)` | Reads one conversion with the `RDATA` command |
| `int32_t dataRead_direct(void)` | Reads one conversion in `RDATAC` mode, sending `RDATAC` first if needed |

### Global variables

These are not declared in the header. Use `extern` to reach them.

| Variable | Meaning |
|---|---|
| `uint8_t RegData[NUM_PAGES][REGS_PER_PAGE]` | The shadow register copy |
| `bool RDATACmode` | True while the device is in continuous read mode |
| `volatile bool g_CRC_ERROR` | Result of the last CRC check on a received frame |

### What `sendCommand()` does after the opcode

| Opcode | Action |
|---|---|
| `WAKEUP` | Waits 2 ms for the crystal oscillator |
| `RDATAC` | Sets `RDATACmode` |
| `SDATAC` | Clears `RDATACmode` |
| `SELFCAL`, `SELFOCAL`, `SELFGCAL`, `SYSOCAL`, `SYSGCAL`, `SYNC` | Waits up to 100 ms for DRDY. **The result is not checked**, so a missing DRDY is not reported |
| `RESET` | Selects page 0, clears `RDATACmode`, restores the `CONFIG1` shadow value to its default, and waits 30 ms |
| Anything else | Nothing |

After `RESET` the other shadow registers are out of date. Call `InitDevice()` or `readRegs()` to refresh them.

## Commands (opcodes)

| Macro | Value | Macro | Value |
|---|---|---|---|
| `OPCODE_NOP` | `0x00` | `OPCODE_SYSGCAL` | `0xF4` |
| `OPCODE_RDATA` | `0x01` | `OPCODE_PWDN` | `0xFA` |
| `OPCODE_RDATAC` | `0x03` | `OPCODE_SYNC` | `0xFC` |
| `OPCODE_SDATAC` | `0x0F` | `OPCODE_STANDBY` | `0xFD` |
| `OPCODE_RREG` | `0x10` + address | `OPCODE_RESET` | `0xFE` |
| `OPCODE_WREG` | `0x50` + address | `OPCODE_WAKEUP` | `0xFF` |
| `OPCODE_SELFCAL` | `0xF0` | `OPCODE_SELFOCAL` | `0xF1` |
| `OPCODE_SELFGCAL` | `0xF2` | `OPCODE_SYSOCAL` | `0xF3` |

`RREG` and `WREG` are built by `regRead()`, `readRegs()`, `regWrite()` and `writeRegs()`. Use those rather than `sendCommand()`.

## Register summary

Reset values are the `..._DEFAULT` macros in the header. `DEV_ID` and `REV_ID` defaults are placeholders, because the real values depend on the part and die revision.

### Page 0

| Address | Register | Default | Fields |
|---|---|---|---|
| `0x00` | `STATUS` | `0x01` | `ORDER` (bit 3), `ACAL` (2), `BUFEN` (1), `DRDY` (0, read only) |
| `0x01` | `MUX` | `0x01` | `PSEL[3:0]` (7:4), `NSEL[3:0]` (3:0). AIN0-AIN7 and AINCOM |
| `0x02` | `ADCON` | `0x20` | `CLK_OUT[1:0]` (6:5), `SDCS[1:0]` (4:3), `PGA[2:0]` (2:0), gain 1 to 128 |
| `0x03` | `DRATE` | `0xF0` | `DR[7:0]`. Valid codes depend on the filter, speed mode and clock |
| `0x04` | `IO` | `0xE0` | `DIR3-DIR0` (7:4), `DIO3-DIO0` (3:0) |
| `0x05-0x07` | `OFC0-2` | `0x00` | Offset calibration, LSB / middle / MSB |
| `0x08-0x0A` | `FSC0-2` | `0x00`, `0x00`, `0x40` | Full-scale calibration, LSB / middle / MSB |
| `0x0F` | `PAGE_PTR` | `0x00` | Page select |

### Page 1

| Address | Register | Default | Fields |
|---|---|---|---|
| `0x00` | `CONFIG0` | `0x14` | `AZERO_EN` (7), `RANGE` (6, bipolar/unipolar), `FORMAT[1:0]` (5:4, 16/24/32 bit), `MODE[1:0]` (3:2, low/mid/high speed), `FILTER[1:0]` (1:0, sinc5/4/3) |
| `0x01` | `CONFIG1` | `0x88` | `XTAL_EN` (7), `DOUT` (6, ADS125R13 only), `CLK_SRC` (5), `CLK_DIV[1:0]` (4:3), `ERR_EN` (2), `R_CRC_EN` (1), `S_CRC_EN` (0) |
| `0x02` | `CONFIG2` | `0x40` | `AZ_DELAY[3:0]` (7:4), `DELAY[3:0]` (3:0), in modulator clock cycles |
| `0x03` | `CRC` | `0x00` | `CRC[7:0]` |
| `0x04` | `STATUS1` | `0x07` | `ADC_ERR` (2), `REG_ERR` (1), `SPI_ERR` (0). All active low |
| `0x05` | `DEV_ID` | placeholder | `0x10` ADS125R11, `0x13` ADS125R13, `0x14` ADS125R14 |
| `0x06` | `REV_ID` | placeholder | Die revision |
| `0x0F` | `PAGE_PTR` | `0x00` | Page select |

The header defines a mask (`..._MASK`) for every field and a named value for most fields, for example `CONFIG0_FORMAT_24BIT` and `ADCON_PGA_128`. Combine them with `|` and write the whole register.

The reset values and field layouts come from the header and were not checked against the data sheet. Verify them before relying on them.

## Header macros

### Check macros

These test a bit in the **shadow copy**, so they are only as current as the last read or write.

| Macro | True when |
|---|---|
| `IS_ACAL_SET` | `STATUS.ACAL` is set |
| `IS_BUFEN_SET` | `STATUS.BUFEN` is set |
| `IS_UNIPOLAR` | `CONFIG0.RANGE` is unipolar |
| `IS_AZERO_EN_SET` | `CONFIG0.AZERO_EN` is set |
| `IS_FORMAT_16BIT`, `IS_FORMAT_24BIT`, `IS_FORMAT_32BIT` | `CONFIG0.FORMAT` matches |
| `IS_CRC_ENABLED` | `CONFIG1.S_CRC_EN` is set |

The driver itself uses only `IS_CRC_ENABLED` and the three `IS_FORMAT_...` macros.

### Defined but not used

These are in the header and nothing in the project uses them: the SPI timing constants (`TD_STARTUP_DELAY`, `TD_CSSC_DELAY`, `TD_SCCS_DELAY`, `TD_SCSC_DELAY_4CLK`, `TD_SCSC_DELAY_24CLK`, `TW_PDL_DELAY`, `TD_DIDO_DELAY_T6`), `DATA_LENGTH_BYTES_MAX`, `STATUS_DEFAULT_MASK`, and the `readMode` enum. The timing constants were calculated for a different clock speed (see the TODO in the header), so do not use them without recalculating.

## How it works

### Shadow registers

`RegData[page][address]` holds the most recent value read or written. `regRead()`, `readRegs()`, `regWrite()` and `writeRegs()` update it. `getRegisterValue()` and the `IS_...` macros read it without any SPI traffic.

Anything that changes inside the device is not visible until you read it again, for example `STATUS.DRDY` and the `STATUS1` error flags.

### Page tracking

`regWrite()` watches for writes to `PAGE_PTR` and updates `currentPage` and the `PAGE_PTR` entry on both pages. `selectRegisterPage()` uses that to avoid sending a redundant write.

### Continuous read mode

While the device is in `RDATAC` mode, register reads and writes would corrupt the data stream. Every register function and `dataRead_byCommand()` therefore sends `SDATAC` first when `RDATACmode` is set. `dataRead_direct()` sends `RDATAC` if the device is not already in that mode.

### Frame buffers

Two static buffers, `dataTx` and `dataRx`, hold one SPI frame each. They are `NUM_REGISTERS_PAGE0 + 4` = 15 bytes, which fits the largest block read (11 registers plus opcode, count and two CRC bytes).

## SPI CRC

When `CONFIG1.S_CRC_EN` is set, the device expects a CRC byte after the command and returns a CRC byte at the end of each response. The driver turns this on and off by reading `IS_CRC_ENABLED` from the shadow copy.

| Function | Frame with CRC enabled |
|---|---|
| `sendCommand()` | `[opcode][CRC-in]` |
| `regRead()` | `[RREG][0x00][CRC-in][don't care][CRC-out]` |
| `readRegs()` | `[RREG][count-1][CRC-in][don't care ...][CRC-out]` |
| `regWrite()` | `[WREG][0x00][value][CRC-in]` |
| `dataRead_byCommand()` | `[RDATA][CRC-in][data bytes][CRC-out]` |
| `dataRead_direct()` | `[data bytes][CRC-out]` |

On every read, the driver computes the CRC of the bytes before `CRC-OUT` and compares it with `CRC-OUT`. A mismatch sets `g_CRC_ERROR`. `regRead()` and `readRegs()` also return it.

- The data is still returned when the check fails. Check `g_CRC_ERROR` after every conversion read.
- `g_CRC_ERROR` is cleared when the CRC is disabled.
- The check is not valid when the `STATUS.ORDER` bit is set (LSB first), because the received CRC byte is not bit reversed.
- `writeRegs()` sends no CRC byte. Use `regWrite()` for each register while the CRC is enabled.

CRC options are in `crc.h`:

| Setting | Default |
|---|---|
| Method | Lookup table (`CRC_LOOKUP`). `CRC_CALCULATION` is the bit-by-bit alternative |
| Word size | `CRC8`. `CRC16` is available |
| Polynomial | `0x07` |
| Seed | `0xFF` (`CRC_INITIAL_SEED`) |

`getCRC(data, length, seed)` returns the CRC. Running it over a message that ends with its own CRC byte returns 0 when the message is correct.

## Reading conversion data

The result length is set by `CONFIG0.FORMAT`, read from the shadow copy: 2 bytes (16-bit), 3 bytes (24-bit) or 4 bytes (32-bit). The reserved format gives 0 bytes.

| Function | Use when |
|---|---|
| `dataRead_byCommand()` | Reading single results. Wait for DRDY first. Works with any mode |
| `dataRead_direct()` | Reading every conversion at the full data rate. Call once per DRDY. Send `SDATAC` to leave the mode |

Both return a sign-extended `int32_t`. In bipolar mode this is two's complement, so `0x007FFFFF` is positive full scale and `0xFF800000` (as 32 bit, `-8388608`) is negative full scale for the 24-bit format.

Wait for DRDY with `waitForDRDYinterrupt()` before reading. The driver does not wait for it.

## Porting

To move the driver to another MCU, provide `spiSendReceiveArrays()`, `delay_ms()` and `waitForDRDYinterrupt()`, and make sure:

- SPI uses the same settings as this project's SysConfig: mode 1 (clock idles low, phase 1), MSB first, with chip select held low for the whole frame. Confirm the mode against the ADS125R1x data sheet.
- The SPI clock is within the device limits for your MCLK.
- `delay_ms()` is accurate for your clock. The delays in this project assume about 31 MHz, which does not match the 96 MHz set in SysConfig. See the project `README.md`.
- `RESET` and `DRDY` are wired to GPIOs. The driver does not use them itself.

## Known limitations

- **Unipolar mode.** `assembleData()` always sign extends. In unipolar mode (`CONFIG0.RANGE`), a result with its top bit set is a large positive value, but it will be returned as negative.
- **`writeRegs()` has no CRC and almost no checking.** Only the first address is checked. The caller must make sure the block fits on the page and in the buffer (at most 13 registers for the data, in practice 11).
- **Calibration waits are not checked.** `sendCommand()` ignores whether DRDY arrived after a calibration command or `SYNC`. The driver comment says `SYNC` stops conversions until `WAKEUP`, so the wait after `SYNC` may time out.
- **Shadow copy and CRC.** CRC framing depends on the shadow copy of `CONFIG1`. If the device is reset by the RESET pin, or was left with the CRC enabled by an earlier run, the shadow copy is wrong until you refresh it, and the first frames will be misframed. Send `OPCODE_RESET` through the driver, then call `InitDevice()`.
- **`InitDevice()` always returns 1.** It does not check the device ID or the CRC result. Check `DEV_ID` yourself.
- **Not interrupt safe.** The driver uses shared static buffers and has no locking. Call it from one context only.
- **Single device.** There is one shadow copy and one chip select.
- **Delay timing.** The delays depend on `delay_ms()`, which assumes a clock speed that does not match the project configuration.
