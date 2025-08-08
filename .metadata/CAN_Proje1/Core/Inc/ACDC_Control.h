#include "main.h"


#define AC_DC_Send_ID 			0x068182FE
#define AC_DC_Receive_ID 		0x0681827E  
#define AC_DC_Set_Param_ID 	0x068180FE
#define AC_DC_Power_ID	 		0x0401117E


 

 typedef struct 
{
	
	float CurrentSens;
	float VoltageSens;
	uint32_t OutputVoltageMem;
	uint32_t OutputCurrentMem;
	uint32_t OutputVoltageSet;		
 	uint32_t OutputCurrentSet;		
 	bool  Output_On;
	uint8_t Error[6];
	uint8_t ErrorNew[6];
	uint8_t ErrorCounter;
	
	int32_t Temprature;
	
	bool  AC_Grid_Connected;
	uint8_t  AC_Grid_Power;
	
} ACDC_Param_t;






void ACDC_Init(void);
void ACDC_CAN_TransmiteLoop(uint32_t tick);
void ACDC_CAN_Receive(uint32_t StdId, uint32_t ExtId, uint8_t *can_data);




