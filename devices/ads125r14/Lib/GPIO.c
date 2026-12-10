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


#include <ti/devices/msp/msp.h>
#include <ti/driverlib/dl_common.h>
#include "ti_msp_dl_config.h"


volatile bool flag_nDRDY_INTERRUPT = false;

//****************************************************************************/
//
// Timing functions
//
/*****************************************************************************/

void delay_ms(const uint32_t delay_time_ms)
{
    uint32_t delayTime = 31e+6 / (1000u);
    delayTime = delayTime * delay_time_ms;
    delay_cycles( delayTime );
}

void delay_us(const uint32_t delay_time_us)
{
    uint32_t delayTime = 31e+6 / (1000000u);
    delayTime = delayTime * delay_time_us;
    delay_cycles( delayTime );
}

bool waitForDRDYinterrupt(uint32_t timeout_ms)
{
    uint32_t timeout = 31e+6 / (1000u); 
    timeout =  timeout_ms * timeout;
    DL_GPIO_clearInterruptStatus(GPIOC, GPIO_DRDYn_PIN);
    flag_nDRDY_INTERRUPT = false;
    DL_GPIO_enableInterrupt(GPIOC, GPIO_DRDYn_PIN);
    // Wait for nDRDY interrupt or timeout
    
     while (!flag_nDRDY_INTERRUPT && timeout--) {}
        return (flag_nDRDY_INTERRUPT);
}

//****************************************************************************/
//
// Interrupts
//
/*****************************************************************************/

void GPIOC_IRQHandler(void)
{
    if (DL_GPIO_getEnabledInterruptStatus(GPIOC, GPIO_DRDYn_PIN)) {
    
        flag_nDRDY_INTERRUPT = true;
        DL_GPIO_disableInterrupt(GPIOC, GPIO_DRDYn_PIN);
        
    }
}