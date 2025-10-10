#ifndef DECLARE_H_
#define DECLARE_H_

#include "global.h"
#include "include/Mqttsendrecv.h"
#include "include/EthercatManager.h"

/* For Plant model */
float LOAD_OUT ;
float LVDT_OUT ;

bool 			BIAS_MODE	=	false;
bool    		EXECUTE		=	true;
bool 	         	GAIN_UPDATE	=	false;
bool 		        SHUTDOWN	=	false;
bool 		        LIMITER		=	false;
bool 		        LIMITER_MODE	=	false;
int 			LIMIT_NUM	=	0;
int			JOG_VALUE	=	0;
int			PREV_JOG_VALUE	=	0;
int64_t 		SampleTimeNS	=	0;
float			LVDT_RESOLUTION	=	0.000115;

float 			PU_plus,PU_minus,PL_plus,PL_minus;
int 			Pos_UL,Pos_LL;

TIME_SEQUENCE_t		TIME_SEQUENCE	=	TEN_THOUSAND_US;
RUNNING_MODE_t		RUNNING_MODE 	= 	PLANT_MODEL;
//RUNNING_MODE_t		RUNNING_MODE 	= 	LVDT_MODE;
STATE_t			STATE		=	INIT_STATE;
STATE_t			PREV_STATE	=	UPS_STATE;


Digi_In_t		Digi_Input;


MACHINE_t		Motor		=	OFF_M;
MACHINE_t		Pressure	=	OFF_M;
MACHINE_t		Encoder		=	OFF_M;
MACHINE_t		LVDT		=	OFF_M;
MACHINE_t		Load_Cell	=	OFF_M;
MACHINE_t		Actuator	=	OFF_M;
MACHINE_t		Oil_Filter	=	OFF_M;
MACHINE_t		Oil_Level	=	OFF_M;
MACHINE_t		Oil_Temperature	=	OFF_M;
MACHINE_t		Oil_Current	=	OFF_M;
MACHINE_t		Error_SW	=	OFF_M;
MACHINE_t		LIMITER_IP	=	OFF_M;

uint8_t 		SC_Number[2];
uint8_t			SC_Repeat[2];
uint8_t			Pattern_Number	=	0;
uint8_t			Pattern_Repeat	=	0;


float			Encoder_data[2][100];		//1 data is equal to 1ms this Encoder_data saves 100ms of data
int			Encoder_dt	=	0;
int			prev_Encoder_dt	=	0;
bool 			COUNTER_START	=	false;
bool 			SINGLE_BUF	= 	false;
bool 			PRESSURE	=	false;
bool 			LVDT_ZERO	=	false;
bool 			SET_EMR		=	false;

int 			RUN_COUNTER_DATA	=	0;
int 			LIMT_COUNTER_DATA	=	0;
int 			FINAL_COUNT_DATA	=	0;
int 			LIMIT_COUNT		=	0;

float			Time[2][100];			//1 data is equal to 1ms this Angle(actuator's angle) saves 100ms of data
float			Angle[2][100];			//1 data is equal to 1ms this Angle(actuator's angle) saves 100ms of data
float			Displacement[2][100];		//1 data is equal to 1ms this Diaplacement(LVDT's displacement) saves 100ms of data
float			Force[2][100];			//1 data is equal to 1ms this Force(Load-cell) saves 100ms of data

/*Variable for the buffer*/

/*Control Valve Angle*/
float			CV_Angle[2][120000];
float			CV_Time[2][120000];

/*Flags for smooth intergration of GUI Thread and CS Thread*/
bool	CycleCompleted	=	true;
bool 	release_one 	=	true;
bool 	release_two 	=	true;
int8_t 	FinalBufIndex	=	-1;
int8_t 	BufferIndex	=	-1;
std::string feedback_file=	"Angle";

GUIConnect GUIConnect_obj;

Mqttsendrecv _mqtt("tcp://localhost:1883","example_client","status/update");
CONTROL_feedback_t CONTROL_feedback;

/*Function to perform State Machines of Steering control */
void emr_checker();
void Plant_model();
void MAIN_FAULT_STATE();
void MAIN_EMR_STATE();
void MAIN_ABN_STATE();
void MAIN_BACKUP_RECOVERY_STATE();
void MAIN_BACKUP_STATE();
void MAIN_RUN_STATE();
void MAIN_READY_STATE();
void MAIN_LEARN_STATE();
void MAIN_ON_STATE();
void MAIN_OFF_STATE();
void MAIN_INIT_STATE();
std::string exec(const char *cmd);
void MAIN_GAIN_CHECK();
void GUI_RUN_MAIN();
void CS_RUN_MAIN();

void STEERING_STATE_MACHINE();
#endif
