
#include <stdbool.h>
#include <stdio.h>
#include "ti_msp_dl_config.h"
#include "cmdline.h"
#include "/Lib/uart.h"
#include "/Lib/SPI.h"
#include "/Apps/example.h"
#include "/Driver/ADS125R1X.h"

extern bool command_received;
#define NUMBER_HIDDEN_FUNCTIONS (0)

// Function prototypes
int Cmd_id(const int argc, const char *argv[]);
int Cmd_testAck(const int argc, const char *argv[]);
int Cmd_call(const int argc, const char *argv[]);
int Cmd_help(const int argc, const char *argv[]);
int Cmd_sendMultiSPIByte(const int argc, const char *argv[]);
int Cmd_sendMultiSPIByte_unified_frame(const int argc, const char *argv[]);
int Cmd_ADC_init(const int argc, const char *argv[]);
int Cmd_CMD(const int argc, const char *argv[]);
int Cmd_rreg(const int argc, const char *argv[]);
int Cmd_wreg(const int argc, const char *argv[]);
int Cmd_Rdata(const int argc, const char *argv[]);
int Cmd_Tx_Loop(const int argc, const char *argv[]);
int Cmd_example_app(const int argc, const char *argv[]);
int Cmd_Mute(const int argc, const char *argv[]);



tCmdLineEntry g_psCmdTable[] =
{
    // hidden functions
    // displayed functions  
    {"help",        Cmd_help,           "Displays a list of firmware commands" },
    {"id",          Cmd_id,      		"Displays firmware information" },
    {"init",        Cmd_ADC_init,       "Read all ADC registers. " },
    {"CMD",         Cmd_CMD,             "Send an op code command ( 0xhh format) " },    
    {"rreg",        Cmd_rreg,           "Read register.  Format: rreg regAddr" },
    {"wreg",        Cmd_wreg,           "Write register.  Format: wreg regAddr regData"},
    {"rdata",       Cmd_Rdata,         "Read ADC data using RDATA command"},
    {"spi",         Cmd_sendMultiSPIByte, "Send multiple bytes. Format: [Value1] [Value2] [Value3]..."},
    {"spi_",        Cmd_sendMultiSPIByte_unified_frame, "Send multiple bytes, single frame. Format: [Value1] [Value2] [Value3]..."},    
    {"TX_loop",     Cmd_Tx_Loop,        "Write 0x5A on the SPI bus forever"},
    {"example",     Cmd_example_app,      "Enter the example application"},

    {0,             0,                  0 } // DO NOT REMOVE!
};


int Cmd_id(const int argc, const char *argv[])
{
    json_id();
    return 0;
}


int Cmd_help(const int argc, const char *argv[])
{


    //
    // Determine whether to show hidden commands
    //
    int startingIndex = NUMBER_HIDDEN_FUNCTIONS;
    if (argc == 2 && (strcmp(argv[1], "showHidden") == 0))
    {
        startingIndex = 0;
    }

    tCmdLineEntry *pEntry;
    pEntry = &g_psCmdTable[NUMBER_HIDDEN_FUNCTIONS];    
    GUI_TransmitStringBlocking("\n--------------------Pin Connections--------------------\n");
    GUI_TransmitStringBlocking("[SPI] CSn \t PB28\n");
    GUI_TransmitStringBlocking("[SPI] SCLK \t PB31\n");
    GUI_TransmitStringBlocking("[SPI] DIN \t PB8\n");
    GUI_TransmitStringBlocking("[SPI] DOUT \t PB14\n");
    GUI_TransmitStringBlocking("\n[ADC] DRDYn \t PC22\n");
    GUI_TransmitStringBlocking("[ADC] RESET \t PC21\n");
    GUI_TransmitStringBlocking("\n------------------Available Commands------------------\n");
    // Enter a loop to read each entry from the command table. 
    while(pEntry->pcCmd)
    {
        // Print the command name and the brief description.
        // json_command(pEntry->pcCmd, pEntry->pcHelp);
        GUI_TransmitStringBlocking((char *)pEntry->pcCmd);
        GUI_TransmitStringBlocking("\t\t");
        GUI_TransmitStringBlocking((char *)pEntry->pcHelp);
        GUI_TransmitStringBlocking("\n");

        // Advance to the next entry in the table.
        pEntry++;
            }
    GUI_TransmitStringBlocking("------------------------------------------------------\n");
    return 0;
}

int Cmd_ADC_init(const int argc, const char *argv[])
{
    DL_GPIO_setPins(GPIOC, GPIO_RESET_PIN);
    InitDevice();
    
    for ( uint8_t i = 0; i < NUM_REGISTERS_PAGE0; i++ )
    {
        json_print8(getRegisterValue(0, i));
    }
    for ( uint8_t i = 0; i < NUM_REGISTERS_PAGE1; i++ )
    {
        json_print8(getRegisterValue(1, i));
    }
}

int Cmd_CMD(const int argc, const char *argv[])
{

    uint8_t ADS_CMD = (uint8_t) strtol(argv[1], NULL, 16);
    sendCommand(ADS_CMD);
}

int Cmd_rreg(const int argc, const char *argv[]) 
{
    uint8_t regAddr = (uint8_t) strtol(argv[1], NULL, 16);

    regRead(regAddr);
    json_print8(getRegisterValue(getRegisterValue(0,0x0F), regAddr));
   
    return (0);
}

int Cmd_wreg(const int argc, const char *argv[])
{
    uint8_t regAddr = (uint8_t) strtol(argv[1], NULL, 16);
    uint8_t regValue = (uint8_t) strtol(argv[2], NULL, 16);
    
    regWrite(regAddr, regValue);
 
    return (0);
}

int Cmd_Rdata(const int argc, const char *argv[]) 
{
    json_print32(dataRead_byCommand());
    return (0);
}


int Cmd_sendMultiSPIByte(const int argc, const char *argv[])
{
    char *end;
    uint8_t TXdata[8] = {0};
    uint8_t RXdata[8] = {0};
 
    for (int i = 1; i < argc; i++)
    {
        TXdata[i-1] = strtoul(argv[i], &end, 16);
        RXdata[i-1]=spiTransfer(TXdata[i-1]);
    }
    json_read(RXdata, argc-1);

    return(0);
}

int Cmd_sendMultiSPIByte_unified_frame(const int argc, const char *argv[])
{
    char *end;
    uint8_t TXdata[8] = {0};
    uint8_t RXdata[8] = {0};
 
    for (int i = 1; i < argc; i++)
    {
        TXdata[i-1] = strtoul(argv[i], &end, 16);
       
    }
    spiSendReceiveArrays(TXdata, RXdata, argc-1);
    json_read(RXdata, argc-1);

    return(0);
}


int Cmd_Tx_Loop(const int argc, const char *argv[])
{

    while (command_received == false)
        {
            delay_cycles(32000);
            spiTransfer(0x5A);
        }
return (0);
}

int Cmd_example_app(const int argc, const char *argv[])
{
    Example();
    return(0);
}

int Cmd_Mute(const int argc, const char *argv[]){
    return(0);
}