#ifndef GLOBAL_H_
#define GLOBAL_H_

#include <iostream>
#include <unistd.h>
#include <fstream>
#include <inttypes.h>
#include <signal.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>
#include <time.h> /* clock_gettime() */
#include <sys/mman.h> /* mlockall() */
#include <sched.h> /* sched_setscheduler() */
#include "../include/GUIConnect/RapidJsonParser.h"
#include "../include/ecrt.h"
#include "include/EthercatManager.h"
#include <boost/math/interpolators/cardinal_cubic_b_spline.hpp>
#include <queue>
#include <mutex>
#include <cmath>
#pragma once

void LockMemory();   // declare function here

void IDLE_pop_fill();
void GUI_RUN_MAIN();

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
	OK,
	FAILED		// Check I/O Module & it's Order
}Beckhoff_t;


typedef enum{

	NONE,		// NO_ALARM
	AL001,		// SENSOR_INVALID
	AL002,		// UPS_POWER_LOSS
	AL003,		// CONTROL_LOOP_TIMING_FAULT
	AL004,		
	AL005,		// POSITION_FEEDBACK_INVALID
	EC001,		// ETHERCAT_FAULT
	EC002,		// ECAT_TOPOLOGY_ERROR
	EC003,		// ECAT_TIMEOUT
	POS001,		// POSITION_WARNING
	POS002,		// POSITION_OUT_OF_RANGE
	POS003,		// POSITION_TIMEOUT
	POS004,		// POSITION_ACCURACY_FAULT
	FOR001,		// FORCE_WARNING
	FOR002,		// FORCE_OUT_OF_RANGE
	FOR003,		// FORCE_TIMEOUT
	FOR004,		// FORCE_ACCURACY_FAULT
	EMR001,		// EMR NEEDS RESTART
        TEM001
}Alarm_t;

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
	uint8_t MOTOR_ON_SW:1;//1
	uint8_t Pressure_up_SW:1;//2
	uint8_t RESET_SW:1;//3
	uint8_t Emr_SW:1;//4
	uint8_t Filter_SW:1;//5
	uint8_t Oil_Level_SW:1;//6
	uint8_t Error_In_SW:1;//7
	uint8_t Over_Current_SW:1;//8
	uint8_t Plant_SW:1;//9
	uint8_t RDY:1;//10
	uint8_t ALM:1;//11
	uint8_t SA:1;//12
        uint8_t Sol_Motor:1;  // for pin 13 input as motor on for solinoid valve
	uint8_t Sol_Pressure:1; // For pin 14 iput as pressure for solinoid valve
	uint8_t ZSP:1;//15
}Digi_Input_t;


typedef union{
	Digi_Input_t dg;
	uint16_t dgi;
}Digi_In_t;
#pragma pack(0)

typedef struct {
	    uint64_t last_ns;
	    uint64_t max_ns;
	    uint32_t deadline_miss;
} task_timing_t;

#define TASK_TIMING_UPDATE(timing, exec_ns, deadline_ns) \
	    do { \
		            (timing).last_ns = (exec_ns); \
		            if ((exec_ns) > (timing).max_ns) \
		                (timing).max_ns = (exec_ns); \
		            if ((exec_ns) > (deadline_ns)) \
		                (timing).deadline_miss++; \
		        } while (0)


/* Task timing monitors */
extern task_timing_t GUI_timing;
extern task_timing_t CS_timing;
extern task_timing_t ECAT_timing;
extern task_timing_t MQTT_timing;
extern task_timing_t PLANT_timing;


void gain_update_val();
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
double Position_PI(double ref);
void gain_update();
void Limit_Checker(int Curr_pos, float min_val, float max_val);

extern	bool			ethercat_need_restart;
extern	bool			ethercat_running;
extern  float 			Total_Amp; 
extern	float			Amp;

extern  bool			MOTOR_ON_SIG;
extern	bool			MOTOR_OFF_SIG;
extern  bool			PRESSURE_ON_SIG;
extern	bool			PRESSURE_OFF_SIG;
extern  bool                    SOLENOID_OFF_SIG;
extern std::queue<float> d_dt;
extern  bool    		EXECUTE;	
extern  bool 	         	GAIN_UPDATE;
extern  bool 		        SHUTDOWN;	
extern 	bool 			PRESSURE;

extern float			user_gain;
extern float			LVDT_User_gain;
extern float			LC_User_gain;



extern bool			DIS_LU_PLUS;
extern bool			DIS_PU_PLUS;
extern bool			DIS_LU_MINUS;
extern bool			DIS_PU_MINUS;
extern bool                     PV_Status;
extern bool 			FOR_PU_PLUS;
extern bool 			FOR_PU_MINUS;
extern bool 			FOR_LU_PLUS;
extern bool 			FOR_LU_MINUS;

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
extern bool 			COUNTER_RUNNING	;
extern bool 			SINGLE_BUF	;
extern float 			ST_;
extern float			idle_st; 

extern bool 			LVDT_ZERO;
extern bool			LC_ZERO;
extern float			LVDT_RESOLUTION;
extern bool 		        LIMITER;
extern bool 		        LIMITER_MODE;

extern std::string 		Wave_type;
extern float CURRENT_TEMPERATURE;
extern float			Frequency_Hz;
extern float 			PU_plus,PU_minus,PL_plus,PL_minus;
extern int 			Pos_UL,Pos_LL;
extern float			Val_UL,Val_LL;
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
extern bool 	UpdatedBuffindex;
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
extern bool 			SET_EMR         ;
//extern Digi_Input_t		Digi_Input	;
extern Digi_In_t		Digi_Input      ;


extern bool JSON_UPDATED;

void ProcessAlarm();    //Alarm Function

extern Beckhoff_t		EK1100_Status;
extern Beckhoff_t		EL1409_Status;
extern Beckhoff_t		EL5101_Status;
extern Beckhoff_t		EL2008_1_Status;
extern Beckhoff_t		EL3008_Status;
extern Beckhoff_t		EL5072_Status;
extern Beckhoff_t		EL3356_Status;
extern Beckhoff_t		EL9512_Status;
extern Beckhoff_t               EL6001_Status;
extern Beckhoff_t               EL2008_2_Status;
extern Beckhoff_t               EL4134_Status;
extern Alarm_t			Alarm_code;

/*For Plant model*/
extern float LOAD_OUT ;
extern float LVDT_OUT ;
extern uint16_t digi_out;
extern std::queue<std::string> log_queue; // For log the events
extern std::mutex log_mutex; // mutex class
void push_log(const std::string& msg);

static inline uint64_t get_time_ns()
	{
	   struct timespec ts;
	   clock_gettime(CLOCK_MONOTONIC, &ts);
           return ((uint64_t)ts.tv_sec * 1000000000ULL) + ts.tv_nsec;
}

#endif

