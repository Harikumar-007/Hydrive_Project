#ifndef DECLARE_H_
#define DECLARE_H_

#include "global.h"
#include "include/Mqttsendrecv.h"
#include "include/EthercatManager.h"
#include <queue>

std::string g_last_alarm_code = "";

std::string Wave_type = ""; 

/* For Plant model */
float LOAD_OUT ;
float LVDT_OUT ;
float Total_Amp =0; 
float ST_=0;
float Amp = 0;
float  CURRENT_TEMPERATURE= 0.0f;
float idle_st = 0.0f;

bool 			BIAS_MODE	=	false;
bool    		EXECUTE		=	true;
bool 	         	GAIN_UPDATE	=	false;
bool 		        SHUTDOWN	=	false;
bool 		        LIMITER		=	false;
bool 		        LIMITER_MODE	=	false;
bool			MOTOR_ON_SIG 	=	false;
bool			MOTOR_OFF_SIG 	= 	false;
bool			PRESSURE_ON_SIG =	false;
bool			PRESSURE_OFF_SIG 	= 	false;
int 			LIMIT_NUM	=	0;
int			JOG_VALUE	=	0;
int			PREV_JOG_VALUE	=	0;
int64_t 		SampleTimeNS	=	0;
float			LVDT_RESOLUTION	=	28555;
float			user_gain	=	0.1;
float			LVDT_User_gain	=	0.1;
float			LC_User_gain	=	0.1;



bool                    PV_Status       =       0;
bool			DIS_LU_PLUS 	= 	false;
bool			DIS_PU_PLUS 	= 	false;
bool			DIS_LU_MINUS 	= 	false;
bool			DIS_PU_MINUS 	= 	false;
bool 			FOR_PU_PLUS  	=       false;
bool 			FOR_PU_MINUS 	= 	false;
bool 			FOR_LU_PLUS  	= 	false;
bool 			FOR_LU_MINUS 	= 	false;

float 			PU_plus,PU_minus,PL_plus,PL_minus;
int 			Pos_UL,Pos_LL;
float			Val_UL,Val_LL;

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

Beckhoff_t 		EK1100_Status	= FAILED;
Beckhoff_t 		EL1409_Status	= FAILED;
Beckhoff_t 		EL5101_Status	= FAILED;
Beckhoff_t 		EL2008_1_Status	= FAILED;
Beckhoff_t 		EL3008_Status	= FAILED;
Beckhoff_t 		EL5072_Status	= FAILED;
Beckhoff_t 		EL3356_Status	= FAILED;
Beckhoff_t 		EL9512_Status	= FAILED;
Beckhoff_t              EL4134_Status 	= FAILED;
Beckhoff_t              EL6001_Status 	= FAILED;
Beckhoff_t              EL2008_2_Status = FAILED;

Alarm_t			Alarm_code	= NONE;


uint8_t 		SC_Number[2];
uint8_t			SC_Repeat[2];
uint8_t			Pattern_Number	=	0;
uint8_t			Pattern_Repeat	=	0;


float			Encoder_data[2][100];		//1 data is equal to 1ms this Encoder_data saves 100ms of data
int			Encoder_dt	=	0;
int			prev_Encoder_dt	=	0;
bool 			COUNTER_START	=	false;
bool 			COUNTER_RUNNING = 	false;
bool 			SINGLE_BUF	= 	false;
bool 			PRESSURE	=	false;
bool 			LVDT_ZERO	=	false;
bool			LC_ZERO		=	false;
bool 			SET_EMR		=	false;

int 			RUN_COUNTER_DATA	=	0;
int 			LIMT_COUNTER_DATA	=	0;
int 			FINAL_COUNT_DATA	=	0;
int 			LIMIT_COUNT		=	0;

float			Time[2][100];			//1 data is equal to 1ms this Angle(actuator's angle) saves 100ms of data
float			Angle[2][100];			//1 data is equal to 1ms this Angle(actuator's angle) saves 100ms of data
float			Displacement[2][100];		//1 data is equal to 1ms this Diaplacement(LVDT's displacement) saves 100ms of data
float			Force[2][100];			//1 data is equal to 1ms this Force(Load-cell) saves 100ms of data
float			Frequency_Hz	=0;

std::queue<float> d_dt;


/*Variable for the buffer*/

/*Control Valve Angle*/
float			CV_Angle[2][120000];
float			CV_Time[2][120000];
bool JSON_UPDATED = false;


/*Flags for smooth intergration of GUI Thread and CS Thread*/
bool	CycleCompleted	=	true;
bool 	release_one 	=	true;
bool 	release_two 	=	true;
bool 	UpdatedBuffindex= 	false;
int8_t 	FinalBufIndex	=	-1;
int8_t 	BufferIndex	=	-1;
std::string feedback_file=	"Angle";

GUIConnect GUIConnect_obj;
Mqttsendrecv _mqtt("tcp://localhost:1883","example_client","status/update");
CONTROL_feedback_t CONTROL_feedback;

/*Function to perform State Machines of Steering control */
void JsonUpdateRunTime();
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

void IDLE_pop_fill();
void STEERING_STATE_MACHINE();
#endif
