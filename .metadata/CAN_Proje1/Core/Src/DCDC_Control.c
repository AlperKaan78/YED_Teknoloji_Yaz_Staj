#include "DCDC_Control.h"
#include "CAN_Control.h"
#include "string.h"

DCDC_Param_t DCDC_Param;
CAN_Param_t CAN_Param;
uint32_t DCDC_CAN_Tick = 0;
uint8_t ErrorCounter = 0;

static  uint8_t  CleanData [8] =   {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
static  uint8_t  PowerOnData [8] = {0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00};

void DCDC_Init(void)
{
	DCDC_Param.Receive_Check = false; 
	
}
void DCDC_Loop (void)
{
	 		if( ( HAL_GetTick()-DCDC_Param.Receive_On_Time) >5000) // DCDC power check in 5 second delay for receive CAN packets 
					DCDC_Param.Receive_Check = false;;
	
}

void DCDC_CAN_TransmiteLoop(void)
{
    uint32_t Voltage_mV;
    uint32_t Current_mA;
    CAN_Status_t status;

    if (DCDC_Param.Output_On == 1)
    {
        status = CAN_Transmit(DC_DC_Output_Set_ID, CleanData);
        if (status != CAN_OK) {
            // Hata işlemi
        }

        status = CAN_Transmit(DC_DC_Send_ID, CleanData);
        if (status != CAN_OK) {
            // Hata işlemi
        }
    }
    else
    {
        status = CAN_Transmit(DC_DC_Output_Set_ID, PowerOnData);
        if (status != CAN_OK) {
            // Hata işlemi
        }
    }

    Voltage_mV = DCDC_Param.OutputVoltageSet * 1000;
    Current_mA = DCDC_Param.OutputCurrentSet * 1000;

    CAN_Param.Byte0 = (uint8_t)(Voltage_mV >> 24);
    CAN_Param.Byte1 = (uint8_t)(Voltage_mV >> 16);
    CAN_Param.Byte2 = (uint8_t)(Voltage_mV >> 8);
    CAN_Param.Byte3 = (uint8_t)(Voltage_mV);
    CAN_Param.Byte4 = (uint8_t)(Current_mA >> 24);
    CAN_Param.Byte5 = (uint8_t)(Current_mA >> 16);
    CAN_Param.Byte6 = (uint8_t)(Current_mA >> 8);
    CAN_Param.Byte7 = (uint8_t)(Current_mA);

    status = CAN_Transmit(DC_DC_Voltage_Current_Set_ID, (uint8_t*)&CAN_Param);
    if (status != CAN_OK) {
        // Hata işlemi
    }

    status = CAN_Transmit(DC_DC_ErrorModule1Send_ID, CleanData);
    status = CAN_Transmit(DC_DC_ErrorModule2Send_ID, CleanData);
}


void DCDC_CAN_Receive(uint32_t StdId, uint32_t ExtId, uint8_t *can_data)
{
			unsigned char byte_array[4] ;
	
	
	   if( DCDC_Param.Output_On == true)
		 {
	
				if(HAL_GetTick() < DCDC_Param.Power_On_Time + 10000)
					return;
		
				DCDC_Param.Receive_On_Time = HAL_GetTick();
				DCDC_Param.Receive_Check = true;  // CCU i�in gerekiyor
		
				switch(ExtId)
				{
						
					case DC_DC_Receive_ID:
						
							byte_array[0] = can_data[3];
							byte_array[1] = can_data[2];
							byte_array[2] = can_data[1];
							byte_array[3] = can_data[0];	
							memcpy(&DCDC_Param.VoltageSens, byte_array, sizeof(DCDC_Param.VoltageSens));
							
							byte_array[0] = can_data[7];
							byte_array[1] = can_data[6];
							byte_array[2] = can_data[5];
							byte_array[3] = can_data[4];	
							memcpy(&DCDC_Param.CurrentSens, byte_array, sizeof(DCDC_Param.CurrentSens));	 
							
		
					break;	
					
					case DC_DC_ErrorModule1Receive_ID:
//						  DCDC_Param.Temprature1 = can_data[4];
							DCDC_Param.ErrorNew[0] = can_data[5];
							DCDC_Param.ErrorNew[1] = can_data[6]& 0xBF;							
							DCDC_Param.ErrorNew[2] = can_data[7]; 	
		
					break;					
					
					case DC_DC_ErrorModule2Receive_ID:
						  DCDC_Param.Temprature2 = can_data[4];
				    	DCDC_Param.Temprature1= can_data[4]-1;
							DCDC_Param.ErrorNew[3] = can_data[5];
							DCDC_Param.ErrorNew[4] = can_data[6] & 0xBF;					
							DCDC_Param.ErrorNew[5] = can_data[7]; 	
		
					break;					
					
				}
				
				if(DCDC_Param.ErrorNew[0] != 0 || DCDC_Param.ErrorNew[1] != 0  || DCDC_Param.ErrorNew[2] != 0 || DCDC_Param.ErrorNew[3] != 0 || DCDC_Param.ErrorNew[4] != 0 || DCDC_Param.ErrorNew[5] != 0) 
				{
					ErrorCounter++;
					if(ErrorCounter > 60)
					{
							DCDC_Param.Error[0] = DCDC_Param.ErrorNew[0];
							DCDC_Param.Error[1] = DCDC_Param.ErrorNew[1];			
							DCDC_Param.Error[2] = DCDC_Param.ErrorNew[2]; 
							DCDC_Param.Error[3] = DCDC_Param.ErrorNew[3]; 
							DCDC_Param.Error[4] = DCDC_Param.ErrorNew[4]; 		
							DCDC_Param.Error[5] = DCDC_Param.ErrorNew[5]; 
					}
					
					ErrorCounter = 0;
				}
				else 
				{
					ErrorCounter = 0;
				}
			}
}


 
