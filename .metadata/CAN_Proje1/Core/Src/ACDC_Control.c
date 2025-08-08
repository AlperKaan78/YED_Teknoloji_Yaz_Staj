#include "ACDC_Control.h"
#include "CAN_Control.h"

ACDC_Param_t ACDC_Param;
extern CAN_Param_t CAN_Param;
uint32_t ACDC_CAN_Tick = 0;
uint32_t ACDC_Power_Tick = 0;
static  uint8_t   AC_DC_Voltage_SetPoint_Query[8] = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00,0x00,0x00} ;
static  uint8_t   AC_DC_Current_SetPoint_Query[8] = {0x01, 0x0F, 0x00, 0x00, 0x00, 0x00,0x00,0x00} ;
static  uint8_t   AC_DC_Voltage_Realtime_Query[8] = {0x01, 0x75, 0x00, 0x00, 0x00, 0x00,0x00,0x00} ;
static  uint8_t   AC_DC_Current_Realtime_Query[8] = {0x01, 0x82, 0x00, 0x00, 0x00, 0x00,0x00,0x00} ;
static  uint8_t   AC_DC_Alarm_Query[8] 						= {0x01, 0x83, 0x00, 0x00, 0x00, 0x00,0x00,0x00} ;
static  uint8_t   AC_DC_Temp_Query[8] 						= {0x01, 0x7F, 0x00, 0x00, 0x00, 0x00,0x00,0x00} ;


void ACDC_Init(void)
{
	ACDC_Param.AC_Grid_Connected = false;
	ACDC_Param.AC_Grid_Power = 16;
}


void ACDC_CAN_TransmiteLoop(uint32_t tick)
{
	
	 if(tick%1000 != ACDC_CAN_Tick)
	{ ACDC_CAN_Tick = tick%1000;
		switch(ACDC_CAN_Tick)
		{
			case 650: CAN_Transmit(AC_DC_Send_ID, &AC_DC_Voltage_SetPoint_Query); break;
			case 660: CAN_Transmit(AC_DC_Send_ID, &AC_DC_Current_SetPoint_Query); break;
			case 670: CAN_Transmit(AC_DC_Send_ID, &AC_DC_Voltage_Realtime_Query); break;
			case 680: CAN_Transmit(AC_DC_Send_ID, &AC_DC_Current_Realtime_Query); break;
			case 690: 
				 if( ACDC_Param.Output_On == true)
					{
						
						CAN_Param.Byte0 = 0x01;
						CAN_Param.Byte1 = 0x00;
						CAN_Param.Byte2 = 0x00;
						CAN_Param.Byte3 = 0x00;
						CAN_Param.Byte4 = ACDC_Param.OutputVoltageSet>>24;
						CAN_Param.Byte5 = ACDC_Param.OutputVoltageSet>>16;
						CAN_Param.Byte6 = ACDC_Param.OutputVoltageSet>>8;
						CAN_Param.Byte7 = ACDC_Param.OutputVoltageSet;		

						CAN_Transmit(AC_DC_Set_Param_ID, &CAN_Param);						
					}
			break;
			case 900: 
				 if( ACDC_Param.Output_On == true)
					{
						
						CAN_Param.Byte0 = 0x01;
						CAN_Param.Byte1 = 0x0F;
						CAN_Param.Byte2 = 0x00;
						CAN_Param.Byte3 = 0x00;
						CAN_Param.Byte4 = ACDC_Param.OutputCurrentSet>>24;
						CAN_Param.Byte5 = ACDC_Param.OutputCurrentSet>>16;
						CAN_Param.Byte6 = ACDC_Param.OutputCurrentSet>>8;
						CAN_Param.Byte7 = ACDC_Param.OutputCurrentSet;		

						CAN_Transmit(AC_DC_Set_Param_ID, &CAN_Param);						
					}
			break;
			case 910: 
				 if( ACDC_Param.Output_On == true)
					{
						CAN_Param.Byte0 = 0x01;
						CAN_Param.Byte1 = 0x32;
						CAN_Param.Byte2 = 0x00;
						CAN_Param.Byte3 = 0x00;
						CAN_Param.Byte4 = 0x00;
						CAN_Param.Byte5 = 0x00;
						CAN_Param.Byte6 = 0x00;
						CAN_Param.Byte7 = 0x00;	

						CAN_Transmit(AC_DC_Set_Param_ID, &CAN_Param);					
					}
			break;
					
			case 920: 
				 if( ACDC_Param.Output_On == false)
					{
						CAN_Param.Byte0 = 0x01;
						CAN_Param.Byte1 = 0x32;
						CAN_Param.Byte2 = 0x00;
						CAN_Param.Byte3 = 0x01;
						CAN_Param.Byte4 = 0x00;
						CAN_Param.Byte5 = 0x00;
						CAN_Param.Byte6 = 0x00;
						CAN_Param.Byte7 = 0x00;	

						CAN_Transmit(AC_DC_Set_Param_ID, &CAN_Param);				
					}
			break;
					
			case 930: CAN_Transmit(AC_DC_Send_ID, &AC_DC_Alarm_Query); break;
      case 940: CAN_Transmit(AC_DC_Send_ID, &AC_DC_Temp_Query); break;
					
					
					
		}
		
		
	}	
	
	   if(ACDC_Param.AC_Grid_Connected) // 2 second timeout AC_Grid_Connected
		 {
			 if( HAL_GetTick() > ACDC_Power_Tick + 5000)
				 ACDC_Param.AC_Grid_Connected = false;
		 }
	
}


void ACDC_CAN_Receive(uint32_t StdId, uint32_t ExtId, uint8_t *can_data)
{
 
	
			switch(ExtId)
			{
				case AC_DC_Power_ID:
					ACDC_Param.AC_Grid_Connected = true;
				  ACDC_Power_Tick = HAL_GetTick();
					break;
				case AC_DC_Receive_ID:
					if(can_data[0] == 0x01)
					{
						uint32_t u32Data = 
									((((uint32_t)(can_data[4]) << 24) |
									((uint32_t)(can_data[5]) << 16) |
									((uint32_t)(can_data[6]) << 8) |
									((uint32_t)(can_data[7])))) 
						/ 0x400;
						
						switch(can_data[1])
						{
							case 0x00:
								ACDC_Param.OutputVoltageMem = u32Data;
							break;
							
							case 0x01:
								ACDC_Param.OutputCurrentMem = u32Data;
							break;
							
							case 0x75:
								if(ACDC_Param.VoltageSens > 4) ACDC_Param.VoltageSens = u32Data + 4; // fix voltage
								else  ACDC_Param.VoltageSens = u32Data ;
							break;	
							
							case 0x7F:
								 ACDC_Param.Temprature = u32Data ;
							break;	
							
							case 0x82:
								ACDC_Param.CurrentSens = u32Data;
							break;	
							
							case 0x83:
								
							  ACDC_Param.ErrorNew[0] = can_data[4] & 0xC0;								
								ACDC_Param.ErrorNew[1] = can_data[5] & 0x99;		
								ACDC_Param.ErrorNew[2] = can_data[6] & 0x3D;
								ACDC_Param.ErrorNew[3] = can_data[7] & 0xE7;
								ACDC_Param.ErrorNew[4] = can_data[2] & 0xFB;
								ACDC_Param.ErrorNew[5] = can_data[3] & 0xBE;	

								if(ACDC_Param.Error[0] != 0 || ACDC_Param.Error[1] != 0  || ACDC_Param.Error[2] != 0 || ACDC_Param.Error[3] != 0 || ACDC_Param.Error[4] != 0 || ACDC_Param.Error[5] != 0) 
								{		
									ACDC_Param.ErrorCounter++;
									if(ACDC_Param.ErrorCounter > 10)
									{
											ACDC_Param.Error[0] = ACDC_Param.ErrorNew[0];
											ACDC_Param.Error[1] = ACDC_Param.ErrorNew[1];			
											ACDC_Param.Error[2] = ACDC_Param.ErrorNew[2]; 
											ACDC_Param.Error[3] = ACDC_Param.ErrorNew[3]; 
											ACDC_Param.Error[4] = ACDC_Param.ErrorNew[4]; 		
											ACDC_Param.Error[5] = ACDC_Param.ErrorNew[5]; 
									}
									
									ACDC_Param.ErrorCounter = 0;									
								}
								else 
								{
									ACDC_Param.ErrorCounter = 0;
								}
							break;	
							
						}
						
					}
				
					
				break;					
 
			}
	
}


