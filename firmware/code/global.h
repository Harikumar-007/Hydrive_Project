#ifndef GLOBAL_H_
#define GLOBAL_H_

#include <iostream>
#include <unistd.h>
#include <fstream>
#include <signal.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>
#include <time.h> /* clock_gettime() */
#include <sys/mman.h> /* mlockall() */
#include <sched.h> /* sched_setscheduler() */
#include "../include/GUIConnect/RapidJsonParser.h"
#include "../include/ecrt.h"
#include <boost/math/interpolators/cardinal_cubic_b_spline.hpp>
#pragma once

void LockMemory();   // declare function here


typedef enum{
	INIT_STATE,
	LEARNING_STATE,
	BIAS_STATE,
	RUNNING_STATE,
	JOG_STATE,
	EMR_STATE,
	UPS_STATE,
	IDLE_STATE,
	LOCK_STATE,
	PAUSE_STATE,
	STOP_STATE
}STATE_t;

typedef enum{
	POWER_OFF_C,
	IDLE_C,
	RESET_C,
	EMR_SW_C,
	EMR_STOP_C,
	STOP_C
}CONTROL_feedback_t;

typedef enum{
	ON_M,
	OFF_M
}MACHINE_t;

typedef enum{
	SAFE_OP,
	OPERATIONAL,
	RUNNING
}EtherCAT_t;

typedef enum{
	PLANT_MODEL,
	LVDT_MODE
}RUNNING_MODE_t;

typedef enum{
	FIVE_HUNDRED_US,
	ONE_THOUSAND_US,
	TWO_THOUSAND_US,
	FIVE_THOUSAND_US,
	TEN_THOUSAND_US
}TIME_SEQUENCE_t;

#pragma pack(1)
typedef struct{
	uint8_t MOTOR_ON_SW:1;
	uint8_t Pressure_up_SW:1;
	uint8_t RESET_SW:1;
	uint8_t Emr_SW:1;
	uint8_t Filter_SW:1;
	uint8_t Oil_Level_SW:1;
	uint8_t Error_In_SW:1;
	uint8_t Over_Current_SW:1;
	uint8_t Plant_SW:1;
}Digi_Input_t;


typedef union{
	Digi_Input_t dg;
	uint16_t dgi;
}Digi_In_t;
#pragma pack(0)



void emr_checker();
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

extern  bool    		EXECUTE;	
extern  bool 	         	GAIN_UPDATE;
extern  bool 		        SHUTDOWN;	
extern 	bool 			PRESSURE;

extern boost::math::interpolators::cardinal_cubic_b_spline<float> spline_AC;

extern STATE_t		        STATE;	
extern STATE_t		        PREV_STATE;
extern RUNNING_MODE_t		RUNNING_MODE;
extern TIME_SEQUENCE_t		TIME_SEQUENCE;
extern int			PREV_JOG_VALUE;
extern int			JOG_VALUE;
extern int			Encoder_dt	;
extern int			prev_Encoder_dt	;
extern bool 			COUNTER_START	;
extern bool 			SINGLE_BUF	;

extern bool 			LVDT_ZERO;
extern float			LVDT_RESOLUTION;
extern bool 		        LIMITER;
extern bool 		        LIMITER_MODE;

extern float 			PU_plus,PU_minus,PL_plus,PL_minus;
extern int 			Pos_UL,Pos_LL;
extern int 			LIMIT_COUNT;

extern std::string feedback_file;

extern int 			RUN_COUNTER_DATA	;
extern int 			LIMT_COUNTER_DATA	;
extern int 			FINAL_COUNT_DATA;
extern int 			LIMIT_COUNT;

extern bool 			BIAS_MODE;
extern float			Time[2][100];			//1 data is equal to 1ms this Angle(actuator's angle) saves 100ms of data
extern float			Encoder_data[2][100];		//1 data is equal to 1ms this Encoder_data saves 100ms of data


extern float			Angle[2][100];			//1 data is equal to 1ms this Angle(actuator's angle) saves 100ms of data
extern float			Displacement[2][100];		//1 data is equal to 1ms this Diaplacement(LVDT's displacement) saves 100ms of data
extern float			Force[2][100];			//1 data is equal to 1ms this Force(Load-cell) saves 100ms of data

extern uint8_t 			SC_Number[2];
extern uint8_t			SC_Repeat[2];
extern uint8_t			Pattern_Number;
extern uint8_t			Pattern_Repeat;
extern int64_t 			SampleTimeNS;

/*Control Valve Angle*/
extern float			CV_Angle[2][120000];
/*Load Cell Force*/
extern float			CV_Time[2][120000];


extern GUIConnect GUIConnect_obj;
extern CONTROL_feedback_t CONTROL_feedback;
void STEERING_STATE_MACHINE(STATE_t state);

/*Flags for smooth intergration of GUI Thread and CS Thread*/
extern bool	CycleCompleted	;
extern bool 	release_one 	;
extern bool 	release_two 	;
extern int8_t 	FinalBufIndex	;
extern int8_t 	BufferIndex	;

extern MACHINE_t		Motor		;
extern MACHINE_t		Error_SW	;
extern MACHINE_t		Pressure	;
extern MACHINE_t		Encoder		;
extern MACHINE_t		LVDT		;
extern MACHINE_t		Load_Cell	;
extern MACHINE_t		Actuator	;
extern MACHINE_t		Oil_Filter	;
extern MACHINE_t		Oil_Level	;
extern MACHINE_t		Oil_Temperature	;
extern MACHINE_t		Oil_Current	;
extern MACHINE_t		LIMITER_IP	;
extern bool 			SET_EMR;
//extern Digi_Input_t		Digi_Input	;
extern Digi_In_t		Digi_Input;

/*For Plant model*/
extern float LOAD_OUT ;
extern float LVDT_OUT ;


#endif

