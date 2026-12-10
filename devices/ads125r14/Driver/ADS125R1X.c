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

/**
 * @file    ADS125R1X.c
 * @brief   SPI driver for the ADS125R1x family (ADS125R11, ADS125R13, ADS125R14) of 24-bit delta-sigma ADCs.
 *
 * The driver provides:
 *  - device commands (RESET, SELFCAL, RDATA, ...) via sendCommand()
 *  - register access for both register pages, with a shadow copy of every register
 *  - conversion data reads, by RDATA command or in RDATAC (continuous) mode
 *
 * The ADS125R1x register map is split into two pages, selected with the PAGE_PTR register (0x0F).
 * PAGE_PTR is readable and writable from both pages. The driver tracks the selected page in
 * @c currentPage so that the shadow copy and the register-address checks stay consistent.
 *
 * The optional SPI CRC (CONFIG1.S_CRC_EN) is handled by sendCommand(), regRead(), regWrite(), readRegs(),
 * dataRead_byCommand() and dataRead_direct(). Reads check the CRC-OUT byte of the response and report the
 * result through @ref g_CRC_ERROR. writeRegs() does not add a CRC byte. See its note. The ORDER bit
 * (LSB-first output) is not supported together with the CRC, because the received CRC byte is not bit-reversed.
 *
 * @note    The SPI transport (spiSendReceiveArrays) and the timing helpers (delay_ms, delay_us,
 *          waitForDRDYinterrupt) are provided by the Lib layer. The CRC routines are in crc.c.
 */
#include "ADS125R1X.h"
#include "/Lib/GPIO.h"
#include "/Lib/SPI.h"
#include "/Driver/crc.h"


//**********************************************************************************
//
// Global Variables
//
//**********************************************************************************
/** @brief Shadow copy of the device registers, indexed [page][address]. Updated on every register read or write.
 *         Read it with getRegisterValue(). It never talks to the device. */
uint8_t RegData[NUM_PAGES][REGS_PER_PAGE];		// Stores the most recent register data read or written (per register page)
/** @brief True while the device is in Read Data Continuous (RDATAC) mode. The register and RDATA functions
 *         send SDATAC first when this is set. */
bool RDATACmode = false;
/** @brief Register page currently selected in the device. PAGE_PTR resets to page 0. */
static regPage currentPage = REG_PAGE0;				// Register page currently selected in the device (PAGE_PTR resets to page 0)
/** @brief SPI transmit frame buffer. Sized for the largest register block (page 0) plus opcode, count and CRC bytes. */
static uint8_t dataTx[NUM_REGISTERS_PAGE0 + 4] =	 {0};
/** @brief SPI receive frame buffer. Same size as @ref dataTx. */
static uint8_t dataRx[NUM_REGISTERS_PAGE0 + 4] =	 {0};
/** @brief Set when the last CRC check on a received frame failed, and cleared when the SPI CRC is disabled.
 *         Updated by regRead(), readRegs(), dataRead_byCommand() and dataRead_direct(). */
volatile bool g_CRC_ERROR = false;

//**********************************************************************************
//
// Static Functions
//
//**********************************************************************************

/**
 * @brief   Returns the number of registers implemented on a page.
 * @param[in] page  Register page.
 * @return  Number of registers on @p page, not counting PAGE_PTR (0x0F).
 */
static uint8_t pageRegisterCount(regPage page)
{
	return (REG_PAGE1 == page) ? NUM_REGISTERS_PAGE1 : NUM_REGISTERS_PAGE0;
}

/**
 * @brief   Checks that a register address is valid on the currently selected page.
 *
 * PAGE_PTR (0x0F) is valid on both pages. All other addresses at or above the page's register count
 * are reserved.
 *
 * @param[in] regnum  Register address (0x00 - 0x0F).
 * @retval true   The address is implemented on the selected page.
 * @retval false  The address is reserved or out of range.
 */
static bool isValidRegister(uint8_t regnum)
{
	return (regnum < pageRegisterCount(currentPage)) || (PAGE_PTR_ADDRESS == regnum);
}

/**
 * @brief   Returns the number of data bytes in one conversion result for the configured data format.
 *
 * The count is 2, 3 or 4 bytes for the 16-, 24- or 32-bit format (CONFIG0.FORMAT), read from the shadow
 * copy. It does not include the opcode or CRC bytes. Returns 0 for the reserved format.
 *
 * @return  Number of conversion data bytes.
 */
static uint8_t calcDataLength (void)
{
	uint8_t bufferLength = 0;

	if(IS_FORMAT_16BIT)	{
		bufferLength = 2;
	}
	else if(IS_FORMAT_24BIT) {
		bufferLength = 3;
	}
	else if (IS_FORMAT_32BIT) {
		bufferLength = 4;
	}
	
	return(bufferLength);
}

/**
 * @brief   Combines received bytes (MSB first) into a sign-extended 32-bit result.
 *
 * The number of bytes used is calcDataLength(). Results shorter than 32 bits are sign-extended from the
 * MSB of the first byte. The sign extension is only meaningful in the bipolar range (two's complement).
 *
 * @param[in] dataRx  Receive buffer containing the data bytes.
 * @param[in] offset  Index of the first data byte in @p dataRx (after the opcode echo and, if enabled, CRC byte).
 * @return    The conversion result as a signed 32-bit value.
 */
static int32_t assembleData(const uint8_t dataRx[], uint8_t offset)
{
	uint32_t result = 0;
	for (int i = 0 ; i < calcDataLength(); i++)
		result = (result << 8) | (dataRx[i + offset]);

	if ( (calcDataLength() < 4 ) && (dataRx[0 + offset] & 0x80) )
		result |= (0xFFFFFFFFu << (8 * calcDataLength()));			// Sign extend

	return (int32_t) result;
}

//**********************************************************************************
//
// Public Functions
//
//**********************************************************************************

/**
 * @brief   Initializes the driver and reads all device registers into the shadow copy.
 *
 * Initializes the CRC engine, waits 30 ms for the device to start up, then reads every register on
 * page 0 and page 1 with readRegs(). Page 0 is left selected on return.
 *
 * @note    This function does not verify the device identity or the register values, and it always
 *          returns 1. To check the device, read DEV_ID from page 1 afterwards.
 *
 * @return  Always 1.
 */
uint8_t InitDevice(void)
{
	initCRC();
	delay_ms(30);	// Startup delay

	selectRegisterPage(REG_PAGE0);
	readRegs(0, NUM_REGISTERS_PAGE0);		// Read all page 0 registers (results are stored in "RegData[REG_PAGE0]")

	selectRegisterPage(REG_PAGE1);
	readRegs(0, NUM_REGISTERS_PAGE1);		// Read all page 1 registers (results are stored in "RegData[REG_PAGE1]")

	selectRegisterPage(REG_PAGE0);			// Leave page 0 selected

	return 1;
}

/**
 * @brief   Sends a single-byte command to the device.
 *
 * When the SPI CRC is enabled, a CRC byte follows the opcode. After the opcode is sent, the function
 * does what the command requires:
 *  - @c OPCODE_WAKEUP        waits 2 ms for the crystal oscillator to start.
 *  - @c OPCODE_RDATAC        sets @ref RDATACmode.
 *  - @c OPCODE_SDATAC        clears @ref RDATACmode.
 *  - @c OPCODE_SELFCAL, @c OPCODE_SELFGCAL, @c OPCODE_SELFOCAL, @c OPCODE_SYSOCAL, @c OPCODE_SYSGCAL and
 *    @c OPCODE_SYNC wait up to 100 ms for DRDY with waitForDRDYinterrupt(). The result of the wait is
 *    not checked, so a missing DRDY is not reported.
 *  - @c OPCODE_RESET         selects page 0, clears @ref RDATACmode, restores the CONFIG1 shadow value
 *                            to its default and waits 30 ms.
 *
 * @note    Per the data sheet, SYNC stops conversions until a WAKEUP command is sent, so DRDY may not
 *          assert while this function waits after SYNC.
 * @note    RESET resets the device registers, but only the CONFIG1 shadow value is restored here. Call
 *          InitDevice() or readRegs() afterwards to refresh the rest of the shadow copy.
 *
 * @param[in] op_code  Command opcode (see the @c OPCODE_ definitions in ADS125R1X.h).
 */
void sendCommand(uint8_t op_code)
{
	dataTx[0] = op_code;
	dataTx[1] = getCRC(dataTx, 1, 0xFF);
	spiSendReceiveArrays(dataTx, dataRx, IS_CRC_ENABLED? 2:1);

	switch(op_code)						// Insert opcode dependent delay after sending opcode?
	{
		case OPCODE_WAKEUP:
			delay_ms(2);		// delay 2ms for crystal osc startup after exiting powerdown (PDS 10.4.5)
			break;
		case OPCODE_RDATA:	
			break;
		case OPCODE_RDATAC:
			RDATACmode = true;
			break;
		case OPCODE_SDATAC:
			RDATACmode = false;
			break;
		case OPCODE_RREG:
			break;
		case OPCODE_WREG:
			break;
		case OPCODE_SELFCAL:
			waitForDRDYinterrupt(100);
			break;
		case OPCODE_SELFGCAL:
			waitForDRDYinterrupt(100);
			break;
		case OPCODE_SELFOCAL:
			waitForDRDYinterrupt(100);
			break;
		case OPCODE_SYSOCAL:
			waitForDRDYinterrupt(100);
			break;
		case OPCODE_SYSGCAL:
			waitForDRDYinterrupt(100);
			break;
		case OPCODE_SYNC:
			waitForDRDYinterrupt(100);
			break;
		case OPCODE_RESET:
			currentPage = REG_PAGE0;	// PAGE_PTR resets to page 0
			RDATACmode = false;
			RegData[REG_PAGE1][CONFIG1_ADDRESS] = CONFIG1_DEFAULT; // Reset crc flag
			delay_ms(30);
			break;
		default:
			break;
	}
	return;
}

/**
 * @brief   Selects the register page used by subsequent register reads and writes.
 *
 * The page is selected by writing PAGE_PTR (accessible from both pages). If @p page is already
 * selected, nothing is sent. @c currentPage is updated by regWrite() when the PAGE_PTR write is recorded.
 *
 * @param[in] page  @c REG_PAGE0 or @c REG_PAGE1.
 */
void selectRegisterPage(regPage page)
{
	uint8_t data = (REG_PAGE1 == page) ? PAGE_PTR_PAGE1 : PAGE_PTR_PAGE0;

	if (page == currentPage)
	{	return;}

	
	regWrite(PAGE_PTR_ADDRESS, data);					// "currentPage" is updated when the PAGE_PTR write is recorded
}

/**
 * @brief   Reads one register from the currently selected page.
 *
 * The value is stored in the shadow copy (@ref RegData) and can be fetched with getRegisterValue().
 * If the device is in RDATAC mode, SDATAC is sent first. When the SPI CRC is enabled, the CRC of the
 * response is checked. @ref g_CRC_ERROR is set or cleared on every call, and it is cleared when the
 * SPI CRC is disabled.
 *
 * @param[in] regnum  Register address. Asserts if it is reserved or out of range for the selected page.
 *
 * @return  True if the CRC check failed. False if it passed or the SPI CRC is disabled.
 */
bool regRead(uint8_t regnum)
{
	
	assert(isValidRegister(regnum));				//Asserts when "regnum" is reserved or out of range for the selected page
	
	if (RDATACmode == true) 				// Enter SDATAC mode prior to reading or writing registers to prevent data corruption
	{						
		sendCommand(OPCODE_SDATAC);
	}
																// ||_IF_NO_CRC_____|___IF_CRC__||
	dataTx[0] = OPCODE_RREG + (regnum & 0x0F);					// ||	OPCODE 		|	OPCODE  ||
	dataTx[1] = 0x00;											// ||	0x00		|	0x00    ||
	dataTx[2] = IS_CRC_ENABLED? getCRC(dataTx, 2, 0xFF): 0x00;	// ||	RegData		|	CRC-in  ||
	dataTx[3] = 0x00;											// ||	don't care	|	RegData ||
	dataTx[4] = 0x00;											// ||	don't care	|	CRC-out ||

	spiSendReceiveArrays(dataTx, dataRx, IS_CRC_ENABLED?5:3);
	
	if (IS_CRC_ENABLED)	{										// validate CRC-out
		g_CRC_ERROR = (getCRC(dataRx, 4, 0xFF) != dataRx[4]);
	}
	else { g_CRC_ERROR = false;}
	
	RegData[currentPage][regnum] = dataRx[IS_CRC_ENABLED?3:2];	// update the shadow register

	return (g_CRC_ERROR);
}

/**
 * @brief   Reads a block of consecutive registers from the currently selected page.
 *
 * The values are stored in the shadow copy (@ref RegData). If the device is in RDATAC mode, SDATAC is
 * sent first. When the SPI CRC is enabled, the CRC of the response is checked.
 *
 * @note    PAGE_PTR (0x0F) is not part of a block read. Read it with regRead().
 *
 * @param[in] regnum  Address of the first register. Asserts if the block does not fit on the page.
 * @param[in] count   Number of registers to read (at least 1).
 *
 * @return  True if the CRC check failed. False if it passed or the SPI CRC is disabled.
 */
bool readRegs(uint8_t regnum, uint8_t count)
{
	assert(count > 0);
	assert( (regnum + count - 1) < pageRegisterCount(currentPage));	// Asserts when false, i.e. "regnum + count - 1" is >= the number of registers on this page
	
	if (RDATACmode == true) 						// Enter SDATAC mode prior to reading or writing registers to prevent data corruption
	{
		sendCommand(OPCODE_SDATAC);
	}

	dataTx[0] = OPCODE_RREG + (regnum & 0x0F);											// Build the transaction
	dataTx[1] = count - 1;

	for (uint8_t i = 0; i < count; i++ ) {
		dataTx[i+2] = 0x00;																// finish building the transaction
	}

	if(IS_CRC_ENABLED)
	{
		dataTx[2] = getCRC(dataTx, 2, 0xFF); 											// add the CRC-in word
		dataTx[count + 2] = 0x00;														// this accounts for the added CRC-in
		dataTx[count + 3] = 0x00;														// this accounts for the CRC-out
	}

	spiSendReceiveArrays(dataTx, dataRx, (IS_CRC_ENABLED?(count + 4): (count + 2)));	// send the frame

	for (uint8_t i = 0; i < count; i++ ) {
		RegData[currentPage][regnum+i] =  dataRx[IS_CRC_ENABLED? (3+i) : (2+i)];		// update the shadow register
	}

	if (IS_CRC_ENABLED)	{																// validate CRC-out
		g_CRC_ERROR = (getCRC(dataRx, 3 + count, 0xFF) != dataRx[3+count]);
	} else { g_CRC_ERROR = false;}

	return (g_CRC_ERROR);
}

/**
 * @brief   Writes one register on the currently selected page.
 *
 * The shadow copy is updated with @p regValue. If the device is in RDATAC mode, SDATAC is sent first.
 * When the SPI CRC is enabled, a CRC byte is appended to the frame. Writing PAGE_PTR (0x0F) also updates
 * @c currentPage and the PAGE_PTR shadow value on both pages.
 *
 * @param[in] regnum    Register address. Asserts if it is reserved or out of range for the selected page.
 * @param[in] regValue  Value to write.
 */
void regWrite(uint8_t regnum, uint8_t regValue)
{
	
	assert(isValidRegister(regnum));				//Asserts when "regnum" is reserved or out of range for the selected page
	
	if (RDATACmode == true) 						// Enter SDATAC mode prior to reading or writing registers to prevent data corruption
	{						
		sendCommand(OPCODE_SDATAC);
	}
																// ||_IF_NO_CRC_____|___IF_CRC__||
	dataTx[0] = OPCODE_WREG + (regnum & 0x0F);					// ||	OPCODE 		|	OPCODE  ||
	dataTx[1] = 0x00;											// ||	0x00		|	0x00    ||
	dataTx[2] = regValue;										// ||	RegData		|	RegData ||
	dataTx[3] = IS_CRC_ENABLED? getCRC(dataTx, 3, 0xFF) : 0x00;	// ||	don't care	|	CRC-in  ||

	spiSendReceiveArrays(dataTx, dataRx, IS_CRC_ENABLED?4:3);
		
	RegData[currentPage][regnum] = regValue;	// update the shadow register
	
	if (regnum == PAGE_PTR_ADDRESS)				// update the page pointer if written
	{	currentPage = ((regValue == PAGE_PTR_PAGE1)? PAGE_PTR_PAGE1 : PAGE_PTR_PAGE0);
		RegData[REG_PAGE0][PAGE_PTR_ADDRESS] = regValue;
		RegData[REG_PAGE1][PAGE_PTR_ADDRESS] = regValue;
	}
}

/**
 * @brief   Writes a block of consecutive registers on the currently selected page.
 *
 * The shadow copy is updated with @p data. If the device is in RDATAC mode, SDATAC is sent first.
 *
 * @note    PAGE_PTR (0x0F) must be written with regWrite() or selectRegisterPage().
 * @note    This function does not append a CRC byte, so it must not be used while the SPI CRC is
 *          enabled. Use regWrite() for each register in that case.
 * @note    Only @p regnum is checked by the assert. The caller must make sure the whole block
 *          (@p regnum to @p regnum + @p count - 1) is valid on the selected page and that the frame fits
 *          the internal buffer.
 *
 * @param[in] regnum  Address of the first register to write.
 * @param[in] count   Number of registers to write (at least 1).
 * @param[in] data    Values to write, one byte per register.
 */
void  writeRegs(uint8_t regnum, uint8_t count, uint8_t *data)
{
	assert(isValidRegister(regnum));				//Asserts when "regnum" is reserved or out of range for the selected page
	
	if (RDATACmode == true) 						// Enter SDATAC mode prior to reading or writing registers to prevent data corruption
	{						
		sendCommand(OPCODE_SDATAC);
	}
																
	dataTx[0] = OPCODE_WREG + (regnum & 0x0F);					
	dataTx[1] = count -	1;										
	
	for (uint8_t i = 0; i < count; i++ ) {
		dataTx[i+2] = data[i];
		RegData[currentPage][regnum + i] = data[i];	// update the shadow register
	}

	spiSendReceiveArrays(dataTx, dataRx, count + 2);
}

/**
 * @brief   Returns the most recent value of a register (read or written) on the given page.
 *
 * This reads the shadow copy. It does not communicate with the device, so it can be out of date if the
 * register changes in hardware (for example STATUS.DRDY or the STATUS1 error flags). Read the register
 * with regRead() or readRegs() first to refresh it.
 *
 * @param[in] page     Register page.
 * @param[in] address  Register address (0x00 - 0x0F). Asserts if it is 0x10 or above.
 *
 * @return  The shadow value of the register.
 */
uint8_t getRegisterValue(regPage page, uint8_t address)
{
	assert(address < REGS_PER_PAGE);

	return RegData[page][address];
}


/**
 * @brief   Reads one conversion result with the RDATA command.
 *
 * Wait for DRDY to go low before calling this function. If the device is in RDATAC mode, SDATAC is sent
 * first. The number of bytes read depends on the data format (16, 24 or 32 bits).
 *
 * When the SPI CRC is enabled, the frame is [RDATA][CRC-IN][data bytes][CRC-OUT]. The CRC of the response
 * is computed over every byte before CRC-OUT, the same way readRegs() does it, and compared with CRC-OUT.
 * The result is reported through @ref g_CRC_ERROR, which is cleared when the SPI CRC is disabled.
 *
 * @note    The function returns the data even when the CRC check fails. Check @ref g_CRC_ERROR after the call.
 *          If the CRC failed, the data sheet allows re-reading the result until the next DRDY pulse.
 * @note    The CRC check is not valid when the ORDER bit is set (LSB-first output).
 *
 * @return  The conversion result, sign-extended to 32 bits. This is two's complement in the bipolar
 *          range, so a value of 0x007FFFFF means positive full scale for the 24-bit format.
 */
int32_t dataRead_byCommand(void)
{

	if (RDATACmode == true) 				// Enter SDATAC mode prior to reading
	{						 
		sendCommand(OPCODE_SDATAC);
	}
	
	dataTx[0] = OPCODE_RDATA;
	for (uint8_t i = 0; i < calcDataLength(); i++)
	{
			dataTx[i+1] = 0x00;
	}

	if(IS_CRC_ENABLED)
	{
		dataTx[1] = getCRC(dataTx, 1, 0xFF);
		dataTx[calcDataLength() + 2] = 0x00;
	}

	spiSendReceiveArrays(dataTx, dataRx, IS_CRC_ENABLED? calcDataLength() + 3: calcDataLength() + 1);
	
	if(IS_CRC_ENABLED)
	{
		g_CRC_ERROR = dataRx[calcDataLength()+ 2] != getCRC(dataRx, calcDataLength()+2, 0xFF);
	} else {g_CRC_ERROR = false;}

	return assembleData(dataRx, IS_CRC_ENABLED?2:1 );
}


/**
 * @brief   Reads one conversion result directly, in Read Data Continuous (RDATAC) mode.
 *
 * If the device is not yet in RDATAC mode, the RDATAC command is sent first. Each call then clocks out
 * one conversion result without an opcode. Call this once per DRDY. Use sendCommand(OPCODE_SDATAC) to
 * leave the mode (the register functions do this automatically).
 *
 * When the SPI CRC is enabled, the frame is [data bytes][CRC-OUT]. The CRC of the data bytes is computed
 * and compared with CRC-OUT, and the result is reported through @ref g_CRC_ERROR. The flag is cleared when
 * the SPI CRC is disabled.
 *
 * @note    The function returns the data even when the CRC check fails. Check @ref g_CRC_ERROR after the call.
 * @note    The CRC check is not valid when the ORDER bit is set (LSB-first output).
 *
 * @return  The conversion result, sign-extended to 32 bits.
 */
extern int32_t dataRead_direct(void)
{

	if (RDATACmode == false)  // Enter RDATAC mode prior to reading 
	{						 
		sendCommand(OPCODE_RDATAC);
	}

	for (uint8_t i = 0; i < calcDataLength(); i++)
	{
			dataTx[i] = 0x00;
	}

	if(IS_CRC_ENABLED)
	{
		dataTx[calcDataLength()] = getCRC(dataTx, calcDataLength(), 0xFF);
	}

	spiSendReceiveArrays(dataTx, dataRx, IS_CRC_ENABLED? calcDataLength()+1: calcDataLength());

	if(IS_CRC_ENABLED)
	{
		g_CRC_ERROR = dataRx[calcDataLength()] != getCRC(dataRx, calcDataLength(), 0xFF);
	} else {g_CRC_ERROR = false;}

	return assembleData(dataRx, 0);

}

