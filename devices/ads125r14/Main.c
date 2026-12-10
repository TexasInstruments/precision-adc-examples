/*
 * Copyright (c) 2021, Texas Instruments Incorporated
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

#include "ti_msp_dl_config.h"
#include "Lib/uart.h"
//#include "user_interface/commands.h"
extern int Cmd_help();
extern int Cmd_id();


volatile bool command_received = false;

int main(void)
{
    /* Initialize peripherals */
    SYSCFG_DL_init();
    DL_SYSCTL_disableSleepOnExit();

    /* Print welcome message to the terminal */
    GUI_TransmitStringBlocking("\n-------------- MSP Terminal Application --------------\n");
    Cmd_id();
   
    /* Enable UART interrupts */
    NVIC_ClearPendingIRQ(UART_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_INST_INT_IRQN);
    NVIC_EnableIRQ(GPIO_INT_IRQN);

    Cmd_help();     // display help message at startup
    DL_GPIO_setPins(GPIOC, GPIO_RESET_PIN);
    /* Main application loop */
    while (1)
    {
        __WFI();
        if (command_received)
        {
            /* Turn on LED1 to indicate that a command is being processed */
            DL_GPIO_clearPins(GPIOA, GPIO_PIN_0_LED_PIN);

            command_received = false;
            process_command();

            /* Turn off LED1 (active low) */
            DL_GPIO_setPins(GPIOA, GPIO_PIN_0_LED_PIN);
        }
    }
}
