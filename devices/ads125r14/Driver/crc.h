/**
 * \copyright Copyright (C) 2021 Texas Instruments Incorporated - http://www.ti.com/
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *    Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 *    Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 *
 *    Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */

/**
 * @file    crc.h
 * @brief   CRC configuration and API for the SPI data-integrity check of the ADS125R1x.
 *
 * @see     APP NOTE: Communication Methods for Data Integrity Using Delta-Sigma Data Converters,
 *          https://www.ti.com/lit/an/sbaa106/sbaa106.pdf
 */

#ifndef CRC_H_
#define CRC_H_

// Standard libraries
#include <stdbool.h>
#include <stdint.h>


//****************************************************************************
//
// Constants
//
//****************************************************************************

/*
 * Select the CRC calculation mode. Define exactly one of CRC_LOOKUP or CRC_CALCULATION.
 */
/** @brief Use a 256-entry lookup table (faster, uses RAM). */
#define CRC_LOOKUP
/** @brief Use the bit-by-bit calculation (slower, no table). Uncomment to select it instead of CRC_LOOKUP. */
//#define CRC_CALCULATION

/*
 * Select the CRC word length. Define exactly one of CRC8 or CRC16.
 */
/** @brief The CRC word is 8 bits wide. */
#define CRC8
/** @brief The CRC word is 16 bits wide. Uncomment to select it instead of CRC8. */
//#define CRC16

/** @brief Data type of a CRC word. It follows the selected CRC word length. */
#ifdef CRC8
    #define CRCWORD                             uint8_t
#elif defined(CRC16)
    #define CRCWORD                             uint16_t
#endif

/** @brief Initial seed value for a new CRC calculation. */
#define CRC_INITIAL_SEED                        ((CRCWORD) 0xFF)

/** @brief CRC polynomial (0x07 = x^8 + x^2 + x + 1 for CRC8). */
#define CRC_POLYNOMIAL                          ((CRCWORD) 0x07)


//*****************************************************************************
//
// Function Prototypes
//
//*****************************************************************************

/**
 * @brief   Initializes the CRC module and builds the lookup table (lookup method only).
 * @return  None.
 */
void initCRC(void);

/**
 * @brief   Calculates the CRC of a block of bytes.
 *
 * To test a message that ends with its CRC byte, pass @c CRC_INITIAL_SEED and the full length.
 * The result is 0 when the CRC is correct.
 *
 * @param[in] dataBytes     Pointer to the data array.
 * @param[in] numberBytes   Number of bytes in the array to process.
 * @param[in] initialValue  CRC seed value, or the partial result of a previous CRC calculation.
 *
 * @return  The calculated CRC word (@c CRCWORD).
 */
CRCWORD getCRC(const uint8_t dataBytes[], uint8_t numberBytes, CRCWORD initialValue);

//uint8_t reverseByte(uint8_t n);


#endif /* CRC_H_ */
