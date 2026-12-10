/* --COPYRIGHT--,BSD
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
 * --/COPYRIGHT--*/


#ifndef ADS125R1X_H_
#define ADS125R1X_H_

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>


// The ADS125R1x register map is split into two pages which are selected with the PAGE_PTR register (0x0F).
// PAGE_PTR is accessible from both pages.
#define NUM_PAGES                   ((uint8_t) 2)
#define REGS_PER_PAGE               ((uint8_t) 16)      // Address space of each page (0x00 - 0x0F)
#define NUM_REGISTERS_PAGE0         ((uint8_t) 11)      // Page 0: STATUS (0x00) ... FSC2 (0x0A)
#define NUM_REGISTERS_PAGE1         ((uint8_t) 7)       // Page 1: CONFIG0 (0x00) ... REV_ID (0x06)

//**********************************************************************************
//
// Device commands
//
//**********************************************************************************
#define OPCODE_NOP				((uint8_t) 0x00)
#define OPCODE_RDATA			((uint8_t) 0x01)
#define OPCODE_RDATAC			((uint8_t) 0x03)
#define OPCODE_SDATAC			((uint8_t) 0x0F)
#define OPCODE_RREG				((uint8_t) 0x10)
#define OPCODE_WREG				((uint8_t) 0x50)
#define OPCODE_SELFCAL			((uint8_t) 0xF0)
#define OPCODE_SELFOCAL			((uint8_t) 0xF1)
#define OPCODE_SELFGCAL			((uint8_t) 0xF2)
#define OPCODE_SYSOCAL			((uint8_t) 0xF3)
#define OPCODE_SYSGCAL			((uint8_t) 0xF4)
#define OPCODE_PWDN             ((uint8_t) 0xFA)
#define OPCODE_SYNC				((uint8_t) 0xFC)
#define OPCODE_STANDBY			((uint8_t) 0xFD)
#define OPCODE_RESET			((uint8_t) 0xFE)
#define OPCODE_WAKEUP			((uint8_t) 0xFF)


/* Register page selection (PAGE_PTR values) */
typedef enum { REG_PAGE0 = 0, REG_PAGE1 = 1 } regPage;

/* Read mode enum */
typedef enum { DIRECT, COMMAND } readMode;

//*****************************************************************************
//
// Function Prototypes
//
//*****************************************************************************

uint8_t  InitDevice(void);
void            selectRegisterPage(regPage page);
bool            regRead(uint8_t regnum);
bool            readRegs(uint8_t regnum, uint8_t count);
void            regWrite(uint8_t regnum, uint8_t regValue);
void            writeRegs(uint8_t regnum, uint8_t count, uint8_t *data);
void            sendCommand(uint8_t op_code);
int32_t         dataRead_byCommand(void);
int32_t         dataRead_direct(void);

// Internal variable getters
uint8_t getRegisterValue(regPage page, uint8_t address);


//**********************************************************************************
//
// Register definitions
//
//**********************************************************************************


//**********************************************************************************
// Page 0 registers (PAGE_PTR = 0x00)
//**********************************************************************************


/* Register 0x00 (STATUS) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |            Reserved[3:0]                  |  ORDER   |   ACAL   |  BUFEN   |   DRDY   |
 * |---------------------------------------------------------------------------------------|
 */

    /* STATUS register address */
    #define STATUS_ADDRESS                                                   ((uint8_t) 0x00)

    /* STATUS default (reset) value */
    #define STATUS_DEFAULT                                                   ((uint8_t) 0x01)
    #define STATUS_DEFAULT_MASK                                              ((uint8_t) 0x0E)

    /* STATUS register field masks */
    #define STATUS_ORDER_MASK                                                ((uint8_t) 0x08)
    #define STATUS_ACAL_MASK                                                 ((uint8_t) 0x04)
    #define STATUS_BUFEN_MASK                                                ((uint8_t) 0x02)
    #define STATUS_DRDY_MASK                                                 ((uint8_t) 0x01)

    /* ORDER field values */
    #define STATUS_ORDER_MSB_FIRST                                           ((uint8_t) 0x00)
    #define STATUS_ORDER_LSB_FIRST                                           ((uint8_t) 0x08)

    /* ACAL field values */
    #define STATUS_ACAL_DISABLED                                             ((uint8_t) 0x00)
    #define STATUS_ACAL_ENABLED                                              ((uint8_t) 0x04)

    /* BUFEN field values */
    #define STATUS_BUFEN_DISABLED                                            ((uint8_t) 0x00)
    #define STATUS_BUFEN_ENABLED                                             ((uint8_t) 0x02)

    /* DRDY (read-only, mirrors the DRDY pin) field values */
    #define STATUS_DRDY_LOW                                                  ((uint8_t) 0x00)
    #define STATUS_DRDY_HIGH                                                 ((uint8_t) 0x01)



/* Register 0x01 (MUX) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                 PSEL[3:0]                 |                 NSEL[3:0]                 |
 * |---------------------------------------------------------------------------------------|
 */

    /* MUX register address */
    #define MUX_ADDRESS                                                      ((uint8_t) 0x01)

    /* MUX default (reset) value */
    #define MUX_DEFAULT                                                      ((uint8_t) 0x01)

    /* MUX register field masks */
    #define MUX_PSEL_MASK                                                    ((uint8_t) 0xF0)
    #define MUX_NSEL_MASK                                                    ((uint8_t) 0x0F)

    /* PSEL field values */
    #define MUX_PSEL_AIN0                                                    ((uint8_t) 0x00)
    #define MUX_PSEL_AIN1                                                    ((uint8_t) 0x10)
    #define MUX_PSEL_AIN2                                                    ((uint8_t) 0x20)
    #define MUX_PSEL_AIN3                                                    ((uint8_t) 0x30)
    #define MUX_PSEL_AIN4                                                    ((uint8_t) 0x40)
    #define MUX_PSEL_AIN5                                                    ((uint8_t) 0x50)
    #define MUX_PSEL_AIN6                                                    ((uint8_t) 0x60)
    #define MUX_PSEL_AIN7                                                    ((uint8_t) 0x70)
    #define MUX_PSEL_AINCOM                                                  ((uint8_t) 0x80)

    /* NSEL field values */
    #define MUX_NSEL_AIN0                                                    ((uint8_t) 0x00)
    #define MUX_NSEL_AIN1                                                    ((uint8_t) 0x01)
    #define MUX_NSEL_AIN2                                                    ((uint8_t) 0x02)
    #define MUX_NSEL_AIN3                                                    ((uint8_t) 0x03)
    #define MUX_NSEL_AIN4                                                    ((uint8_t) 0x04)
    #define MUX_NSEL_AIN5                                                    ((uint8_t) 0x05)
    #define MUX_NSEL_AIN6                                                    ((uint8_t) 0x06)
    #define MUX_NSEL_AIN7                                                    ((uint8_t) 0x07)
    #define MUX_NSEL_AINCOM                                                  ((uint8_t) 0x08)



/* Register 0x02 (ADCON) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * | RESERVED |     CLK_OUT[1:0]    |      SDCS[1:0]      |            PGA[2:0]            |
 * |---------------------------------------------------------------------------------------|
 */

    /* ADCON register address */
    #define ADCON_ADDRESS                                                    ((uint8_t) 0x02)

    /* ADCON default (reset) value */
    #define ADCON_DEFAULT                                                    ((uint8_t) 0x20)

    /* ADCON register field masks */
    #define ADCON_RESERVED_MASK                                              ((uint8_t) 0x80)
    #define ADCON_CLK_OUT_MASK                                               ((uint8_t) 0x60)
    #define ADCON_SDCS_MASK                                                  ((uint8_t) 0x18)
    #define ADCON_PGA_MASK                                                   ((uint8_t) 0x07)

    /* CLK_OUT field values */
    #define ADCON_CLK_OUT_OFF                                                ((uint8_t) 0x00)
    #define ADCON_CLK_OUT_DIV1                                               ((uint8_t) 0x20)
    #define ADCON_CLK_OUT_DIV2                                               ((uint8_t) 0x40)
    #define ADCON_CLK_OUT_DIV4                                               ((uint8_t) 0x60)

    /* SDCS field values */
    #define ADCON_SDCS_OFF                                                   ((uint8_t) 0x00)
    #define ADCON_SDCS_0p5uA                                                 ((uint8_t) 0x08)
    #define ADCON_SDCS_2uA                                                   ((uint8_t) 0x10)
    #define ADCON_SDCS_10uA                                                  ((uint8_t) 0x18)

    /* PGA field values */
    #define ADCON_PGA_1                                                      ((uint8_t) 0x00)
    #define ADCON_PGA_2                                                      ((uint8_t) 0x01)
    #define ADCON_PGA_4                                                      ((uint8_t) 0x02)
    #define ADCON_PGA_8                                                      ((uint8_t) 0x03)
    #define ADCON_PGA_16                                                     ((uint8_t) 0x04)
    #define ADCON_PGA_32                                                     ((uint8_t) 0x05)
    #define ADCON_PGA_64                                                     ((uint8_t) 0x06)
    #define ADCON_PGA_128                                                    ((uint8_t) 0x07)



/* Register 0x03 (DRATE) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                        DR[7:0]                                        |
 * |---------------------------------------------------------------------------------------|
 */

    /* DRATE register address */
    #define DRATE_ADDRESS                                                    ((uint8_t) 0x03)

    /* DRATE default (reset) value */
    #define DRATE_DEFAULT                                                    ((uint8_t) 0xF0)
    // TODO: Valid DR codes depend on the digital filter, speed mode and clock (see the Digital Filter section of the datasheet).

    /* DRATE register field masks */
    #define DRATE_DR_MASK                                                    ((uint8_t) 0xFF)

 

/* Register 0x04 (IO) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |   DIR3   |   DIR2   |   DIR1   |   DIR0   |   DIO3   |   DIO2   |   DIO1   |   DIO0   |
 * |---------------------------------------------------------------------------------------|
 */

    /* IO register address */
    #define IO_ADDRESS                                                       ((uint8_t) 0x04)

    /* IO default (reset) value */
    #define IO_DEFAULT                                                       ((uint8_t) 0xE0)

    /* IO register field masks */
    #define IO_DIR3_MASK                                                     ((uint8_t) 0x80)
    #define IO_DIR2_MASK                                                     ((uint8_t) 0x40)
    #define IO_DIR1_MASK                                                     ((uint8_t) 0x20)
    #define IO_DIR0_MASK                                                     ((uint8_t) 0x10)
    #define IO_DIO3_MASK                                                     ((uint8_t) 0x08)
    #define IO_DIO2_MASK                                                     ((uint8_t) 0x04)
    #define IO_DIO1_MASK                                                     ((uint8_t) 0x02)
    #define IO_DIO0_MASK                                                     ((uint8_t) 0x01)

    /* DIR3 (D3 pin) field values */
    #define IO_DIR3_OUTPUT                                                   ((uint8_t) 0x00)
    #define IO_DIR3_INPUT                                                    ((uint8_t) 0x80)

    /* DIR2 (D2 pin) field values */
    #define IO_DIR2_OUTPUT                                                   ((uint8_t) 0x00)
    #define IO_DIR2_INPUT                                                    ((uint8_t) 0x40)

    /* DIR1 (D1/ERROR pin) field values */
    #define IO_DIR1_OUTPUT                                                   ((uint8_t) 0x00)
    #define IO_DIR1_INPUT                                                    ((uint8_t) 0x20)

    /* DIR0 (D0/CLKOUT pin) field values */
    #define IO_DIR0_OUTPUT                                                   ((uint8_t) 0x00)
    #define IO_DIR0_INPUT                                                    ((uint8_t) 0x10)

    /* DIO3 (D3 pin) field values */
    #define IO_DIO3_LOW                                                      ((uint8_t) 0x00)
    #define IO_DIO3_HIGH                                                     ((uint8_t) 0x08)

    /* DIO2 (D2 pin) field values */
    #define IO_DIO2_LOW                                                      ((uint8_t) 0x00)
    #define IO_DIO2_HIGH                                                     ((uint8_t) 0x04)

    /* DIO1 (D1/ERROR pin) field values */
    #define IO_DIO1_LOW                                                      ((uint8_t) 0x00)
    #define IO_DIO1_HIGH                                                     ((uint8_t) 0x02)

    /* DIO0 (D0/CLKOUT pin) field values */
    #define IO_DIO0_LOW                                                      ((uint8_t) 0x00)
    #define IO_DIO0_HIGH                                                     ((uint8_t) 0x01)



/* Register 0x05 (OFC0) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      OFC_LSB[7:0]                                     |
 * |---------------------------------------------------------------------------------------|
 */

    /* OFC0 register address */
    #define OFC0_ADDRESS                                                     ((uint8_t) 0x05)

    /* OFC0 default (reset) value */
    #define OFC0_DEFAULT                                                     ((uint8_t) 0x00)

    /* OFC0 register field masks */
    #define OFC0_OFC_LSB_MASK                                                ((uint8_t) 0xFF)



/* Register 0x06 (OFC1) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      OFC_MID[7:0]                                     |
 * |---------------------------------------------------------------------------------------|
 */

    /* OFC1 register address */
    #define OFC1_ADDRESS                                                     ((uint8_t) 0x06)

    /* OFC1 default (reset) value */
    #define OFC1_DEFAULT                                                     ((uint8_t) 0x00)

    /* OFC1 register field masks */
    #define OFC1_OFC_MID_MASK                                                ((uint8_t) 0xFF)



/* Register 0x07 (OFC2) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      OFC_MSB[7:0]                                     |
 * |---------------------------------------------------------------------------------------|
 */

    /* OFC2 register address */
    #define OFC2_ADDRESS                                                     ((uint8_t) 0x07)

    /* OFC2 default (reset) value */
    #define OFC2_DEFAULT                                                     ((uint8_t) 0x00)

    /* OFC2 register field masks */
    #define OFC2_OFC_MSB_MASK                                                ((uint8_t) 0xFF)



/* Register 0x08 (FSC0) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      FSC_LSB[7:0]                                     |
 * |---------------------------------------------------------------------------------------|
 */

    /* FSC0 register address */
    #define FSC0_ADDRESS                                                     ((uint8_t) 0x08)

    /* FSC0 default (reset) value */
    #define FSC0_DEFAULT                                                     ((uint8_t) 0x00)

    /* FSC0 register field masks */
    #define FSC0_FSC_LSB_MASK                                                ((uint8_t) 0xFF)



/* Register 0x09 (FSC1) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      FSC_MID[7:0]                                     |
 * |---------------------------------------------------------------------------------------|
 */

    /* FSC1 register address */
    #define FSC1_ADDRESS                                                     ((uint8_t) 0x09)

    /* FSC1 default (reset) value */
    #define FSC1_DEFAULT                                                     ((uint8_t) 0x00)

    /* FSC1 register field masks */
    #define FSC1_FSC_MID_MASK                                                ((uint8_t) 0xFF)



/* Register 0x0A (FSC2) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      FSC_MSB[7:0]                                     |
 * |---------------------------------------------------------------------------------------|
 */

    /* FSC2 register address */
    #define FSC2_ADDRESS                                                     ((uint8_t) 0x0A)

    /* FSC2 default (reset) value */
    #define FSC2_DEFAULT                                                     ((uint8_t) 0x40)

    /* FSC2 register field masks */
    #define FSC2_FSC_MSB_MASK                                                ((uint8_t) 0xFF)



/* Register 0x0F (PAGE_PTR) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                     PAGE_PTR[7:0]                                     |
 * |---------------------------------------------------------------------------------------|
 */

    /* PAGE_PTR register address */
    #define PAGE_PTR_ADDRESS                                                 ((uint8_t) 0x0F)

    /* PAGE_PTR default (reset) value */
    #define PAGE_PTR_DEFAULT                                                 ((uint8_t) 0x00)
    // PAGE_PTR is present at address 0x0F on both pages.

    /* PAGE_PTR register field masks */
    #define PAGE_PTR_PAGE_PTR_MASK                                           ((uint8_t) 0xFF)

    /* PAGE_PTR field values */
    #define PAGE_PTR_PAGE0                                                   ((uint8_t) 0x00)
    #define PAGE_PTR_PAGE1                                                   ((uint8_t) 0x01)



//**********************************************************************************
// Page 1 registers (PAGE_PTR = 0x01)
//**********************************************************************************


/* Register 0x00 (CONFIG0) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * | AZERO_EN |  RANGE   |     FORMAT[1:0]     |      MODE[1:0]      |     FILTER[1:0]     |
 * |---------------------------------------------------------------------------------------|
 */

    /* CONFIG0 register address */
    #define CONFIG0_ADDRESS                                                  ((uint8_t) 0x00)

    /* CONFIG0 default (reset) value */
    #define CONFIG0_DEFAULT                                                  ((uint8_t) 0x14)

    /* CONFIG0 register field masks */
    #define CONFIG0_AZERO_EN_MASK                                            ((uint8_t) 0x80)
    #define CONFIG0_RANGE_MASK                                               ((uint8_t) 0x40)
    #define CONFIG0_FORMAT_MASK                                              ((uint8_t) 0x30)
    #define CONFIG0_MODE_MASK                                                ((uint8_t) 0x0C)
    #define CONFIG0_FILTER_MASK                                              ((uint8_t) 0x03)

    /* AZERO_EN field values */
    #define CONFIG0_AZERO_EN_OFF                                             ((uint8_t) 0x00)
    #define CONFIG0_AZERO_EN_ON                                              ((uint8_t) 0x80)

    /* RANGE field values */
    #define CONFIG0_RANGE_BIPOLAR                                            ((uint8_t) 0x00)
    #define CONFIG0_RANGE_UNIPOLAR                                           ((uint8_t) 0x40)

    /* FORMAT field values */
    #define CONFIG0_FORMAT_16BIT                                             ((uint8_t) 0x00)
    #define CONFIG0_FORMAT_24BIT                                             ((uint8_t) 0x10)
    #define CONFIG0_FORMAT_32BIT                                             ((uint8_t) 0x20)

    /* MODE field values */
    #define CONFIG0_MODE_LOW_SPEED                                           ((uint8_t) 0x00)
    #define CONFIG0_MODE_MID_SPEED                                           ((uint8_t) 0x04)
    #define CONFIG0_MODE_HIGH_SPEED                                          ((uint8_t) 0x08)

    /* FILTER field values */
    #define CONFIG0_FILTER_SINC5                                             ((uint8_t) 0x00)
    #define CONFIG0_FILTER_SINC4                                             ((uint8_t) 0x01)
    #define CONFIG0_FILTER_SINC3                                             ((uint8_t) 0x02)



/* Register 0x01 (CONFIG1) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * | XTAL_EN  |   DOUT   | CLK_SRC  |     CLK_DIV[1:0]    |  ERR_EN  | R_CRC_EN | S_CRC_EN |
 * |---------------------------------------------------------------------------------------|
 */

    /* CONFIG1 register address */
    #define CONFIG1_ADDRESS                                                  ((uint8_t) 0x01)

    /* CONFIG1 default (reset) value */
    #define CONFIG1_DEFAULT                                                  ((uint8_t) 0x88)

    /* CONFIG1 register field masks */
    #define CONFIG1_XTAL_EN_MASK                                             ((uint8_t) 0x80)
    #define CONFIG1_DOUT_MASK                                                ((uint8_t) 0x40)
    #define CONFIG1_CLK_SRC_MASK                                             ((uint8_t) 0x20)
    #define CONFIG1_CLK_DIV_MASK                                             ((uint8_t) 0x18)
    #define CONFIG1_ERR_EN_MASK                                              ((uint8_t) 0x04)
    #define CONFIG1_R_CRC_EN_MASK                                            ((uint8_t) 0x02)
    #define CONFIG1_S_CRC_EN_MASK                                            ((uint8_t) 0x01)

    /* XTAL_EN field values */
    #define CONFIG1_XTAL_EN_OFF                                              ((uint8_t) 0x00)
    #define CONFIG1_XTAL_EN_ON                                               ((uint8_t) 0x80)

    /* DOUT (ADS125R13 only: DOUT/DRDY pin operation when CS is high) field values */
    #define CONFIG1_DOUT_TRISTATE                                            ((uint8_t) 0x00)
    #define CONFIG1_DOUT_ACTIVE                                              ((uint8_t) 0x40)

    /* CLK_SRC field values */
    #define CONFIG1_CLK_SRC_EXTERNAL                                         ((uint8_t) 0x00)
    #define CONFIG1_CLK_SRC_INTERNAL                                         ((uint8_t) 0x20)

    /* CLK_DIV field values */
    #define CONFIG1_CLK_DIV_2                                                ((uint8_t) 0x00)
    #define CONFIG1_CLK_DIV_4                                                ((uint8_t) 0x08)
    #define CONFIG1_CLK_DIV_6                                                ((uint8_t) 0x10)
    #define CONFIG1_CLK_DIV_8                                                ((uint8_t) 0x18)

    /* ERR_EN field values */
    #define CONFIG1_ERR_EN_DIO                                               ((uint8_t) 0x00)
    #define CONFIG1_ERR_EN_ERROR_OUT                                         ((uint8_t) 0x04)

    /* R_CRC_EN field values */
    #define CONFIG1_R_CRC_EN_DISABLED                                        ((uint8_t) 0x00)
    #define CONFIG1_R_CRC_EN_ENABLED                                         ((uint8_t) 0x02)

    /* S_CRC_EN field values */
    #define CONFIG1_S_CRC_EN_DISABLED                                        ((uint8_t) 0x00)
    #define CONFIG1_S_CRC_EN_ENABLED                                         ((uint8_t) 0x01)



/* Register 0x02 (CONFIG2) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |               AZ_DELAY[3:0]               |                 DELAY[3:0]                |
 * |---------------------------------------------------------------------------------------|
 */

    /* CONFIG2 register address */
    #define CONFIG2_ADDRESS                                                  ((uint8_t) 0x02)

    /* CONFIG2 default (reset) value */
    #define CONFIG2_DEFAULT                                                  ((uint8_t) 0x40)

    /* CONFIG2 register field masks */
    #define CONFIG2_AZ_DELAY_MASK                                            ((uint8_t) 0xF0)
    #define CONFIG2_DELAY_MASK                                               ((uint8_t) 0x0F)

    /* AZ_DELAY (number of fMOD cycles) field values */
    #define CONFIG2_AZ_DELAY_0                                               ((uint8_t) 0x00)
    #define CONFIG2_AZ_DELAY_8                                               ((uint8_t) 0x10)
    #define CONFIG2_AZ_DELAY_16                                              ((uint8_t) 0x20)
    #define CONFIG2_AZ_DELAY_24                                              ((uint8_t) 0x30)
    #define CONFIG2_AZ_DELAY_32                                              ((uint8_t) 0x40)
    #define CONFIG2_AZ_DELAY_40                                              ((uint8_t) 0x50)
    #define CONFIG2_AZ_DELAY_48                                              ((uint8_t) 0x60)
    #define CONFIG2_AZ_DELAY_56                                              ((uint8_t) 0x70)
    #define CONFIG2_AZ_DELAY_64                                              ((uint8_t) 0x80)
    #define CONFIG2_AZ_DELAY_80                                              ((uint8_t) 0x90)
    #define CONFIG2_AZ_DELAY_96                                              ((uint8_t) 0xA0)
    #define CONFIG2_AZ_DELAY_112                                             ((uint8_t) 0xB0)
    #define CONFIG2_AZ_DELAY_128                                             ((uint8_t) 0xC0)
    #define CONFIG2_AZ_DELAY_144                                             ((uint8_t) 0xD0)
    #define CONFIG2_AZ_DELAY_160                                             ((uint8_t) 0xE0)
    #define CONFIG2_AZ_DELAY_176                                             ((uint8_t) 0xF0)

    /* DELAY (number of fMOD cycles) field values */
    #define CONFIG2_DELAY_0                                                  ((uint8_t) 0x00)
    #define CONFIG2_DELAY_8                                                  ((uint8_t) 0x01)
    #define CONFIG2_DELAY_16                                                 ((uint8_t) 0x02)
    #define CONFIG2_DELAY_24                                                 ((uint8_t) 0x03)
    #define CONFIG2_DELAY_32                                                 ((uint8_t) 0x04)
    #define CONFIG2_DELAY_40                                                 ((uint8_t) 0x05)
    #define CONFIG2_DELAY_48                                                 ((uint8_t) 0x06)
    #define CONFIG2_DELAY_56                                                 ((uint8_t) 0x07)
    #define CONFIG2_DELAY_64                                                 ((uint8_t) 0x08)
    #define CONFIG2_DELAY_80                                                 ((uint8_t) 0x09)
    #define CONFIG2_DELAY_96                                                 ((uint8_t) 0x0A)
    #define CONFIG2_DELAY_112                                                ((uint8_t) 0x0B)
    #define CONFIG2_DELAY_128                                                ((uint8_t) 0x0C)
    #define CONFIG2_DELAY_144                                                ((uint8_t) 0x0D)
    #define CONFIG2_DELAY_160                                                ((uint8_t) 0x0E)
    #define CONFIG2_DELAY_176                                                ((uint8_t) 0x0F)



/* Register 0x03 (CRC) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                        CRC[7:0]                                       |
 * |---------------------------------------------------------------------------------------|
 */

    /* CRC register address */
    #define CRC_ADDRESS                                                      ((uint8_t) 0x03)

    /* CRC default (reset) value */
    #define CRC_DEFAULT                                                      ((uint8_t) 0x00)

    /* CRC register field masks */
    #define CRC_CRC_MASK                                                     ((uint8_t) 0xFF)



/* Register 0x04 (STATUS1) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                    RESERVED[4:0]                     | ADC_ERR  | REG_ERR  | SPI_ERR  |
 * |---------------------------------------------------------------------------------------|
 */

    /* STATUS1 register address */
    #define STATUS1_ADDRESS                                                  ((uint8_t) 0x04)

    /* STATUS1 default (reset) value */
    #define STATUS1_DEFAULT                                                  ((uint8_t) 0x07)

    /* STATUS1 register field masks */
    #define STATUS1_RESERVED_MASK                                            ((uint8_t) 0xF8)
    #define STATUS1_ADC_ERR_MASK                                             ((uint8_t) 0x04)
    #define STATUS1_REG_ERR_MASK                                             ((uint8_t) 0x02)
    #define STATUS1_SPI_ERR_MASK                                             ((uint8_t) 0x01)

    /* ADC_ERR (active low, read-only) field values */
    #define STATUS1_ADC_ERR_ERROR                                            ((uint8_t) 0x00)
    #define STATUS1_ADC_ERR_OK                                               ((uint8_t) 0x04)

    /* REG_ERR (active low, write 1 to clear) field values */
    #define STATUS1_REG_ERR_ERROR                                            ((uint8_t) 0x00)
    #define STATUS1_REG_ERR_OK                                               ((uint8_t) 0x02)

    /* SPI_ERR (active low, write 1 to clear) field values */
    #define STATUS1_SPI_ERR_ERROR                                            ((uint8_t) 0x00)
    #define STATUS1_SPI_ERR_OK                                               ((uint8_t) 0x01)



/* Register 0x05 (DEV_ID) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      DEV_ID[7:0]                                      |
 * |---------------------------------------------------------------------------------------|
 */

    /* DEV_ID register address */
    #define DEV_ID_ADDRESS                                                   ((uint8_t) 0x05)

    /* DEV_ID default (reset) value */
    #define DEV_ID_DEFAULT                                                   ((uint8_t) 0x00)
    // Reset value is device dependent (xxh); DEV_ID_DEFAULT is a placeholder.

    /* DEV_ID register field masks */
    #define DEV_ID_DEV_ID_MASK                                               ((uint8_t) 0xFF)

    /* DEV_ID field values */
    #define DEV_ID_ADS125R11                                                 ((uint8_t) 0x10)
    #define DEV_ID_ADS125R13                                                 ((uint8_t) 0x13)
    #define DEV_ID_ADS125R14                                                 ((uint8_t) 0x14)



/* Register 0x06 (REV_ID) definition
 * |---------------------------------------------------------------------------------------|
 * |   Bit 7  |   Bit 6  |   Bit 5  |   Bit 4  |   Bit 3  |   Bit 2  |   Bit 1  |   Bit 0  |
 * |---------------------------------------------------------------------------------------|
 * |                                      REV_ID[7:0]                                      |
 * |---------------------------------------------------------------------------------------|
 */

    /* REV_ID register address */
    #define REV_ID_ADDRESS                                                   ((uint8_t) 0x06)

    /* REV_ID default (reset) value */
    #define REV_ID_DEFAULT                                                   ((uint8_t) 0x00)
    // Reset value is die revision dependent (xxh); REV_ID_DEFAULT is a placeholder.

    /* REV_ID register field masks */
    #define REV_ID_REV_ID_MASK                                               ((uint8_t) 0xFF)



/* Register 0x0F (PAGE_PTR) is present on both pages - see the Page 0 definition above. */



//*****************************************************************************
//
// Macros
//
//*****************************************************************************

/** Register bit checking macros...
 *  Return true if register bit is set (since last read or write).
 */
#define IS_ACAL_SET         ((bool) (getRegisterValue(REG_PAGE0, STATUS_ADDRESS)  & STATUS_ACAL_MASK))
#define IS_BUFEN_SET        ((bool) (getRegisterValue(REG_PAGE0, STATUS_ADDRESS)  & STATUS_BUFEN_MASK))
#define IS_UNIPOLAR         ((bool) (getRegisterValue(REG_PAGE1, CONFIG0_ADDRESS) & CONFIG0_RANGE_MASK))
#define IS_AZERO_EN_SET     ((bool) (getRegisterValue(REG_PAGE1, CONFIG0_ADDRESS) & CONFIG0_AZERO_EN_MASK))
#define IS_FORMAT_16BIT     ((bool) ((getRegisterValue(REG_PAGE1, CONFIG0_ADDRESS) & CONFIG0_FORMAT_MASK) == CONFIG0_FORMAT_16BIT))
#define IS_FORMAT_24BIT     ((bool) ((getRegisterValue(REG_PAGE1, CONFIG0_ADDRESS) & CONFIG0_FORMAT_MASK) == CONFIG0_FORMAT_24BIT))
#define IS_FORMAT_32BIT     ((bool) ((getRegisterValue(REG_PAGE1, CONFIG0_ADDRESS) & CONFIG0_FORMAT_MASK) == CONFIG0_FORMAT_32BIT))
#define IS_CRC_ENABLED      ((bool) (getRegisterValue(REG_PAGE1, CONFIG1_ADDRESS) & CONFIG1_S_CRC_EN_MASK))

#endif /* ADS125R1X_H_ */