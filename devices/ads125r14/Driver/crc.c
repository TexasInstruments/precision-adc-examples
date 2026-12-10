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
 * @file    crc.c
 * @brief   CRC calculation for the SPI data-integrity check of the ADS125R1x.
 *
 * The CRC is computed either bit by bit (@c CRC_CALCULATION) or with a 256-entry lookup table
 * (@c CRC_LOOKUP). The method, word width (CRC8 or CRC16) and polynomial are selected in crc.h.
 */

#include "crc.h"

//*****************************************************************************
//
// Internal variables and function prototypes
//
//*****************************************************************************

static CRCWORD calculateCRC(const uint8_t dataBytes[], uint8_t numberBytes, CRCWORD initialValue);

#ifdef CRC_LOOKUP
    /** @brief True once the lookup table has been built. */
    static bool initialized = false;
    /** @brief Lookup table, indexed by the data byte XORed with the CRC (CRC8). Built by initTable(). */
    static CRCWORD crcLookupTable[256];
    static void initTable(void);
    static CRCWORD lookupCRC(const uint8_t dataBytes[], uint8_t numberBytes, CRCWORD initialValue);
#endif


//*****************************************************************************
//
// Functions
//
//*****************************************************************************

/**
 * @brief   Initializes the CRC module.
 *
 * With the lookup method (@c CRC_LOOKUP) this builds the lookup table for the polynomial set by
 * @c CRC_POLYNOMIAL in crc.h. With the calculation method it does nothing. Calling it is optional
 * with the lookup method, because getCRC() builds the table on first use.
 *
 * @return  None.
 */
void initCRC(void)
{
#ifdef CRC_LOOKUP
    initTable();
    initialized = true;
#endif
}


/**
 * @brief   Calculates the CRC of a block of bytes.
 *
 * Uses the lookup table or the bit-by-bit calculation, depending on the method selected in crc.h.
 *
 * To calculate the CRC of a 3-byte message:
 * @code
 * CRCWORD crc = getCRC(data, 3, CRC_INITIAL_SEED);
 * @endcode
 *
 * To test a 4-byte message that ends with its CRC byte (the result is 0 when the CRC is correct):
 * @code
 * bool error = (bool) getCRC(data, 4, CRC_INITIAL_SEED);
 * @endcode
 *
 * @param[in] dataBytes     Pointer to the data array.
 * @param[in] numberBytes   Number of bytes in the array to process.
 * @param[in] initialValue  CRC seed value, or the partial result of a previous CRC calculation.
 *                          Use @c CRC_INITIAL_SEED when starting a new calculation.
 *
 * @return  The calculated CRC word (@c CRCWORD).
 */
CRCWORD getCRC(const uint8_t dataBytes[], uint8_t numberBytes, CRCWORD initialValue)
{
#ifdef CRC_CALCULATION
    return calculateCRC(dataBytes, numberBytes, initialValue);
#endif

#ifdef CRC_LOOKUP
    if (!initialized) { initTable(); }
    return lookupCRC(dataBytes, numberBytes, initialValue);
#endif
}


#ifdef CRC_LOOKUP
/**
 * @brief   Builds the CRC lookup table.
 *
 * Entry @c i holds the CRC of the single byte @c i, calculated with a seed of 0.
 *
 * @return  None.
 */
static void initTable(void)
{
    uint8_t value;
    unsigned int i;
    for (i = 0; i < 256; ++i)
    {
        value = (uint8_t) i;
        crcLookupTable[i] = calculateCRC(&value, 1, 0x00);
    }
}


/**
 * @brief   Calculates the CRC of a block of bytes with the lookup table.
 *
 * @param[in] dataBytes     Pointer to the data array.
 * @param[in] numberBytes   Number of bytes in the array to process.
 * @param[in] initialValue  CRC seed value, or the partial result of a previous CRC calculation.
 *
 * @return  The calculated CRC word (@c CRCWORD).
 */
static CRCWORD lookupCRC(const uint8_t dataBytes[], uint8_t numberBytes, CRCWORD initialValue)
{
    CRCWORD crc = initialValue;
    unsigned int i;
    for (i = 0; i < numberBytes; ++i)
    {
#ifdef CRC8
        crc = crcLookupTable[crc ^ dataBytes[i]];
#elif defined(CRC16)
        crc = ((crc & 0x00FF) << 8) ^ crcLookupTable[((crc & 0xFF00) >> 8) ^ dataBytes[i]];
#endif       
    }
    return crc;
}
#endif


/**
 * @brief   Calculates the CRC of a block of bytes for the selected CRC polynomial, bit by bit.
 *
 * Bytes are processed MSB first.
 *
 * @note    This calculation is not optimized for speed.
 *
 * @param[in] dataBytes     Pointer to the first element of the data byte array.
 * @param[in] numberBytes   Number of bytes to use in the CRC calculation.
 * @param[in] initialValue  Seed value, or the partial result of a previous calculation.
 *                          Use @c CRC_INITIAL_SEED when beginning a new CRC computation.
 *
 * @return  The calculated CRC word (@c CRCWORD).
 */
static CRCWORD calculateCRC(const uint8_t dataBytes[], uint8_t numberBytes, CRCWORD initialValue)
{
    int         bitIndex, byteIndex;
    bool        dataMSb;                        /* Most significant bit of data byte */
    bool        crcMSb;                         /* Most significant bit of crc byte  */

    // Initial value of crc register
    CRCWORD crc = initialValue;

    // Loop through all bytes in the dataBytes[] array
    for (byteIndex = 0; byteIndex < numberBytes; byteIndex++)
    {
        // Point to most significant bit
        bitIndex = 0x80u;

        // Loop through all bits in the current byte
        while (bitIndex > 0)
        {
            // Check MSB's of data and crc
            dataMSb = (bool) (dataBytes[byteIndex] & bitIndex);

#ifdef CRC8
            crcMSb  = (bool) (crc & 0x80u);
#elif defined(CRC16)
            crcMSb  = (bool) (crc & 0x8000u);
#endif

            // Update crc register
            crc <<= 1;
            if (dataMSb ^ crcMSb) { crc ^= CRC_POLYNOMIAL; }

            // Shift MSb pointer to the next data bit
            bitIndex >>= 1;
        }
    }

    return crc;
}

#if 0   // The following code shows how to perform bit reversal, if needed...
/**
 * @brief   Reverses the bit order of a byte.
 *
 * @param[in] n  Input byte value.
 *
 * @return  The byte with its bits reversed (bit 7 becomes bit 0, and so on).
 */
uint8_t reverseByte(uint8_t n)
{                                               // n = {7,6,5,4,3,2,1,0}
    n = (n & 0xF0) >> 4 | (n & 0x0F) << 4;      // n = {3,2,1,0,7,6,5,4}
    n = (n & 0xCC) >> 2 | (n & 0x33) << 2;      // n = {1,0,3,2,5,4,7,6}
    n = (n & 0xAA) >> 1 | (n & 0x55) << 1;      // n = {0,1,2,3,4,5,6,7}
    return n;
}
#endif