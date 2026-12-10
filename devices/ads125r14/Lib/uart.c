/* --COPYRIGHT--,BSD
 * Copyright (c) 2019, Texas Instruments Incorporated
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
//*****************************************************************************
//         GUI Interface
//
// API to send and receive data from GUI using JSON protocol
//
// Texas Instruments, Inc.

#include "ti_msp_dl_config.h"
#include "uart.h"
#include "/user_interface/cmdline.h"

/**** External Variables ******************************************************/
extern volatile bool command_received;

/**** Local Variables *********************************************************/
static char rxString[MAX_STR_LEN_RX];  // String to receive data
static char txString[MAX_STR_LEN_TX];  // String to transmit data

/**** Local Function Prototypes ***********************************************/
void itoa(int32_t value, char *result);
static bool rxStringAccumulate(char data);

/**** Local Functions *********************************************************/

void GUI_TransmitCharBlocking(char character)
{
    DL_UART_transmitDataBlocking(UART_INST, character);
}


void GUI_TransmitStringBlocking(char *str)
{
    uint16_t i;
    for (i = 0; i < strlen(str); i++) {
        if (str[i] != 0) {
            GUI_TransmitCharBlocking(str[i]);
        }
    }
}


//! \brief Converts a number into a string
//!
//! \return none
#define BASE 10
void itoa(int32_t value, char *result)
{
    char *ptr = result, *ptr1 = result, tmp_char;
    uint32_t tmp_value;

    tmp_value = labs(value);
    do {
        *ptr++ = "0123456789"[tmp_value % BASE];
        tmp_value /= BASE;
    } while (tmp_value);

    // Apply negative sign
    if (value < 0) *ptr++ = '-';
    *ptr-- = '\0';
    while (ptr1 < ptr) {
        tmp_char = *ptr;
        *ptr--   = *ptr1;
        *ptr1++  = tmp_char;
    }
}


//! \brief Callback function for GUI HAL. Called when byte is received.
//!
//! \param[in] byte is the byte received from GUI Comm interface.
//!
//! \return true if end of command string was reached
static bool rxStringAccumulate(char byte)
{
    static uint16_t charCnt = 0;
    bool end = false;

    if (charCnt >= MAX_STR_LEN_RX) { charCnt = 0; } // overflow
    switch (byte)
    {
        case '\r': // carriage return (0x0D)
        case '\n': // line feed (0x0A)
            end = (charCnt > 0);
            charCnt = 0;
            break;

        case '\b':  // backspace  (0x08)
            if (charCnt > 0) {
                rxString[charCnt--] = '\0';
                rxString[charCnt] = '\0';
            }
            break;

        default:
            rxString[charCnt++] = byte; // append
            rxString[charCnt] = '\0';
            break;
    }
    return end;
}


void json_keyvalue(char const *key, char const *value)
{
    snprintf(txString, sizeof(txString), "{\"%s\":\"%s\"}\n", key, value);
    GUI_TransmitStringBlocking(txString);
}

void json_console(const char *value) { json_keyvalue("console", value); }
void json_echo(const char *value) { json_keyvalue("echo", value); }
void json_state(const char *value) { json_keyvalue("state", value); }

void json_print8(uint8_t data)
{
    
    snprintf(txString, sizeof(txString), "{\"Value\":[\"%02X\"", data);
    
           
    strncat(txString, "]}\n", sizeof(txString) - strlen(txString) - 1);
    GUI_TransmitStringBlocking(txString);
}

void json_print32(uint32_t data)
{
    
    snprintf(txString, sizeof(txString), "{\"Value\":[\"%08X\"", data);
    
           
    strncat(txString, "]}\n", sizeof(txString) - strlen(txString) - 1);
    GUI_TransmitStringBlocking(txString);
}

void json_id(void)
{
    const char *name = "MSPM33 CLI";
    const char *version = "1.0.0";
    snprintf(txString, sizeof(txString), "\n{\"id\":{\"name\":\"%s\",\"version\":\"%s\"}}\n\n", name, version);
    GUI_TransmitStringBlocking(txString);
}

void json_timestamp(void)
{
    snprintf(txString, sizeof(txString), "{\"timestamp\":{\"date\":\"%s\", \"time\":\"%s\"}}\n", __DATE__, __TIME__);
    GUI_TransmitStringBlocking(txString);
}

void json_i2c_ack(bool ack)
{
    snprintf(txString, sizeof(txString), "{\"ack\":%s}\n", ack ? "true" : "false");
    GUI_TransmitStringBlocking(txString);
}

void json_read(uint8_t data[], uint8_t length)
{
    char temp[6];
    snprintf(txString, sizeof(txString), "{\"interface_read\":[\"%02X\"", data[0]);
    for (int i = 1; i < length; i++) {
        snprintf(temp, sizeof(temp), ",\"%02X\"", data[i]);
        strncat(txString, temp, sizeof(txString) - strlen(txString) - 1);
    }
    strncat(txString, "]}\n", sizeof(txString) - strlen(txString) - 1);
    GUI_TransmitStringBlocking(txString);
}


void json_cmdline(int error)
{
    switch (error)
    {
        case CMDLINE_BAD_CMD:
            json_keyvalue("error", "Bad command");
            break;

        case CMDLINE_TOO_MANY_ARGS:
            json_keyvalue("error", "Too many arguments");
            break;

        case CMDLINE_TOO_FEW_ARGS:
            json_keyvalue("error", "Too few arguments");
            break;
            
        case CMDLINE_INVALID_ARG:
            json_keyvalue("error", "Invalid argument");
            break;
    }
}


void process_command(void)
{
    json_echo(rxString);

    // Re-enable RX interrupt
    DL_UART_Main_enableInterrupt(UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    // Process and run associated command
    
    int error = CmdLineProcess(rxString);
    json_cmdline(error);
    json_state("idle");
        
    // Re-enable RX interrupt
    DL_UART_Main_enableInterrupt(UART_INST, DL_UART_MAIN_INTERRUPT_RX);

}

/* Blocks until any key is pressed. The byte is consumed and not passed to the command parser. */
void waitForAnyKey(void)
{
       uint8_t dummy;

    DL_UART_Main_disableInterrupt(UART_INST, DL_UART_MAIN_INTERRUPT_RX);

    /* Discard anything already buffered */
    while (DL_UART_Main_receiveDataCheck(UART_INST, &dummy)) { }

    /* Wait for a fresh keystroke */
    while (!DL_UART_Main_receiveDataCheck(UART_INST, &dummy)) { }

    /* Discard any trailing bytes (e.g. the \n of a \r\n pair) */
    delay_ms(5);
    while (DL_UART_Main_receiveDataCheck(UART_INST, &dummy)) { }

    /* The keystroke set the RX interrupt flag. Clear it before re-enabling, or the ISR fires with an empty FIFO. */
    DL_UART_Main_clearInterruptStatus(UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_INST_INT_IRQN);

    DL_UART_Main_enableInterrupt(UART_INST, DL_UART_MAIN_INTERRUPT_RX);
}

void UART_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_INST)) {

        case DL_UART_MAIN_IIDX_RX:
            command_received = rxStringAccumulate(DL_UART_Main_receiveDataBlocking(UART_INST));
            if (command_received) {
                // Disable RX interrupts until command is processed
                DL_UART_Main_disableInterrupt(UART_INST, DL_UART_MAIN_INTERRUPT_RX);
            }
            break;

        default:
            break;
    }
}