#include "stdint.h"
#include "stdbool.h"

#define DC_DC_Voltage_Current_Set_ID 			0x029C3FF0
#define DC_DC_Output_Set_ID						0x029A3FF0
#define DC_DC_Send_ID 							0x02813FF0
#define DC_DC_Receive_ID 						0x0281F03F
#define DC_DC_ErrorModule1Receive_ID 			0x0284F0A0
#define DC_DC_ErrorModule2Receive_ID 			0x0284F080
#define DC_DC_ErrorModule1Send_ID 				0x0284A0F0
#define DC_DC_ErrorModule2Send_ID 				0x028480F0

// ErrorCounter değişkeni çıkarıldı.
typedef struct
{
	float CurrentSens;
	float VoltageSens;
	uint32_t OutputVoltageMem;
	uint32_t OutputCurrentMem;
	uint32_t OutputVoltageSet;		
	uint32_t OutputCurrentSet;
	bool  Output_On ;
	uint32_t Receive_On_Time;	
	bool  Receive_Check ;
	uint32_t Power_On_Time;	
	uint32_t Power_KW_Sec;	 
	int8_t Temprature1;
	int8_t Temprature2;
	uint8_t Error[6];
	uint8_t ErrorNew[6];
} DCDC_Param_t;



void DCDC_Init(void);
void DCDC_Loop (void);
void DCDC_CAN_TransmiteLoop();
void DCDC_CAN_Receive(uint32_t StdId, uint32_t ExtId, uint8_t *can_data);



