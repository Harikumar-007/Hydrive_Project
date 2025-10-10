#include "../global.h"
#include "../global_02.h"
#include "EthercatManager.h"

#define TIME 0.001

struct timespec time_cs,tm_m,prev_tm_m,start_tm;
int total_error =0,prev_error=0,diff_error =0;
float kp =0,ki=0, kd=0,DT=0.001;
static bool initialized = false;
static double current_ema = 0;


struct timespec threadAddTimespecByNs(struct timespec ts, int64_t ns)
{
	ts.tv_nsec += ns;

	while (ts.tv_nsec >= 1'000'000'000)
	{
		++ts.tv_sec;
		ts.tv_nsec -= 1'000'000'000;
	}

	while (ts.tv_nsec < 0)
	{
		--ts.tv_sec;
		ts.tv_nsec += 1'000'000'000;
	}
	return ts;
}

/**
 *@pos -->> for the position value which we want
 *@X1  -->> for the time of the start time 
 *@X2  -->> for the time of the end time
 *@Y1  -->> for the time of the start time
 *@Y2  -->> for the time of the end time
 *
 *
 *
 */
double CS_Interpolation(double pos,double X1,double X2,double Y1,double Y2)
{
	return (Y1+(((pos-X1)*(Y2-Y1))/(X2-X1)));

}


// Function to compute the Exponential Moving Average (EMA)
static double EMAmovingAverage(double value,double alpha) {
        if (!initialized) {
            // Initialize with the first value
            current_ema = value;
            initialized = true;
        } else {
            // Update the EMA
            current_ema = alpha * value + (1 - alpha) * current_ema;
        }
        return current_ema;
}


double _d_interpolation_Kp_func(double X){
	double X1;double X2;double Y1;double Y2;
	double INPUT_TABLE[7] = {-32767,-16383,-8191,0,8191,16383,32767};
	double OUTPUT_TABLE[7] = {-32767,-16380,-8190,0,8190,16380,32767};
	if(X <= INPUT_TABLE[0])
	{
		return OUTPUT_TABLE[0];
	}
	else if(X >= INPUT_TABLE[6])
	{
		return OUTPUT_TABLE[6];
	}
	for(int i =1;i<7;i++)
	{
		if((X > INPUT_TABLE[i]) && (X <= INPUT_TABLE[i + 1]))
		{
			X1 = INPUT_TABLE[i];
			X2 = INPUT_TABLE[i+1];
			Y1 = OUTPUT_TABLE[i];
			Y2 = OUTPUT_TABLE[i+1];
		}
	}
	double return_val = Y1+(((X-X1)*(Y2-Y1))/(X2-X1));
	return return_val;
}

float Ceiling_limit(float value)
{
	return roundf(value * 100.0f) / 100.0f;
}


int16_t LVDT_PID(float SV)
{
	//std::cout<<"SV ::"<<SV;
	SV = Ceiling_limit((SV/5)*3275);
	float error = SV - getLVDT();
	total_error = total_error + error;
	diff_error = error - prev_error;
	prev_error = error;
	//printf("Expected ::%f:: Output::%f\n",SV ,(kp*error + ki*total_error*DT + kd*diff_error/DT));
	return (0.85*error + 0.01*total_error*DT + 0.05*diff_error/DT);
	//return (kp*error + ki*total_error*DT + kd*diff_error/DT);
}


int16_t LC_PID(float SV)
{
	//std::cout<<"SV ::"<<SV;
	SV = Ceiling_limit((SV/10)*3275);
	float error = SV - getLoad();
	total_error =total_error + error;
	diff_error = error - prev_error;
	prev_error =error; 
	return (kp*error + ki*total_error*DT + kd*diff_error/DT);
}

int16_t PID_Controller(float SV)
{
	if(feedback_file == "Distance"){
		return LVDT_PID(SV);
	}else if(feedback_file == "Force"){
		return LC_PID(SV);
	}else{
		return 0;
	}
}


void SMOTH_STOP()
{
	for(int temp=1;temp<=100;temp++)
	{
		SendPosition(PID_Controller(CS_Interpolation(temp,1,100,CV_Angle[BufferIndex][CycleDuration[BufferIndex]-1],0)*327.6f));
		usleep(1000);
	}
}


void CS_LOGIC(int FireCount){
	recv_domain();
	SendPosition(PID_Controller(CV_Angle[BufferIndex][FireCount]));
	SendLoad();
	SendLVDT();
	SendPlantLoad();
	SendPlantLVDT();
	update_value();
	send_domain();
	time_cs= threadAddTimespecByNs(time_cs, 1'000'000);
	clock_gettime(CLOCK_MONOTONIC,&tm_m);
	if((tm_m.tv_sec - prev_tm_m.tv_sec) > 0)
	{
		clock_gettime(CLOCK_MONOTONIC,&prev_tm_m);
	}
	usleep(1000);
	//clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &time_cs, NULL);
}

void load_data_to_mqtt_buffer(int mqtt_buf,int no_count,int CyFireCount)
{
	Time[mqtt_buf][no_count] = ((float)time_cs.tv_sec - (start_tm.tv_sec)) + ((float)time_cs.tv_nsec/(1'000'000'000) - (float)start_tm.tv_nsec/(1'000'000'000));
	Angle[mqtt_buf][no_count] = ((float)getLVDT()/3275)*5;
	Displacement[mqtt_buf][no_count] = CV_Angle[BufferIndex][CyFireCount];
	Force[mqtt_buf][no_count] = EMAmovingAverage(((float)getLoad()/3275)*10,0.01);
}

void gain_update(){
	std::ifstream file("/opt/yata_neri/Cycles/gain.txt");
	if (!file.is_open())
	{
		std::cerr << "Error opening file." << std::endl;
		return;
	}
	std::unordered_map<std::string, float> parameters;
	std::string line;
	while (std::getline(file, line))
	{
		std::istringstream iss(line);
		std::string key;
		float value;
		if (std::getline(iss, key, ':') && (iss >> value))
		{
			parameters[key] = value;
		}
	}
	file.close();
	kp = parameters["Kp"];
	ki = parameters["Ki"];
	kd = parameters["Kd"];
}

void Limit_Checker(int Curr_pos)
{
	if(Curr_pos == Pos_UL)
	{
		if(feedback_file == "Distance")
		{
			if((((float)getLVDT()/3275)*5 > PU_plus) || (((float)getLVDT()/3275)*5 < PL_plus))
			{
				LIMT_COUNTER_DATA=LIMT_COUNTER_DATA+1;
			}
				
		}else if(feedback_file == "Force"){
			if((((float)getLoad()/3275)*10 > PU_plus) || (((float)getLoad()/3275)*10 < PL_plus))
			{
				LIMT_COUNTER_DATA=LIMT_COUNTER_DATA+1;
			}
		}
	}
	if(Curr_pos == Pos_LL)
	{
		if(feedback_file == "Distance")
		{
			if((((float)getLVDT()/3275)*5 > PU_minus) || (((float)getLVDT()/3275)*5 < PL_minus))
			{
				LIMT_COUNTER_DATA=LIMT_COUNTER_DATA+1;
			}
		}else if(feedback_file == "Force"){
			if((((float)getLoad()/3275)*10 > PU_minus) || (((float)getLoad()/3275)*10 < PL_minus))
			{
				LIMT_COUNTER_DATA=LIMT_COUNTER_DATA+1;
			}
		}
	}
	if(LIMIT_COUNT < LIMT_COUNTER_DATA)
	{
		std::cout<<"Limit Count::"<<LIMIT_COUNT<<"LIMIT_COUNTER_DATA"<<LIMT_COUNTER_DATA<<"\n";
		LIMITER_IP = ON_M;
		std::cout<<" inside EMR_STATE"<<"\n";
//STATE = EMR_STATE;
	}

}

void Plant_Mode_Run(){
	//Runs only when the system in Run mode
	clock_gettime(CLOCK_MONOTONIC,&prev_tm_m);
	clock_gettime(CLOCK_MONOTONIC,&start_tm);
	total_error = 0;
	prev_error = 0;
	LIMT_COUNTER_DATA = 0;
	if(STATE == BIAS_STATE){
		for(int temp=1;temp<=100;temp++)
		{
			//std::cout<<CS_Interpolation(temp,1,100,0,CV_Angle[BufferIndex][0])*327.6f<<"\n";
			SendPosition(PID_Controller(CS_Interpolation(temp,1,100,0,CV_Angle[BufferIndex][0])*327.6f));
			usleep(1000);
		}
		STATE = RUNNING_STATE;
	}

	if(STATE == RUNNING_STATE){
		int mqtt_buf = 0;
		//std::cout<<"OUT OF FIRING COUNT------------------------------------------------------\n";
		clock_gettime(CLOCK_MONOTONIC,&time_cs);
		gain_update();
		while(!CycleCompleted)
		{
			sending = true;
			if(STATE != RUNNING_STATE)	break;
			int no_count = 0;
			int CyFireCount = 1;
			struct timespec start_tm,end_tm;
			clock_gettime(CLOCK_MONOTONIC,&start_tm);
			while(CyFireCount < CycleDuration[BufferIndex])
			{
				//std::cout<<"BU\n";
				if(STATE != RUNNING_STATE)	break;
				CS_LOGIC(CyFireCount);
				//if(LIMITER_MODE)			Limit_Checker(CyFireCount);
				if(CV_Angle[BufferIndex][CyFireCount] == 0)
				{
					//std::cout<<"Data is ::"<<CV_Angle[BufferIndex][CyFireCount]<<"Len is::"<<CyFireCount<<"\n";
				}
				if(CyFireCount%10 == 0 && CyFireCount != 0)
				{
					load_data_to_mqtt_buffer(mqtt_buf,no_count,CyFireCount);
					_mqtt.recv_values( mqtt_buf,10);
					(mqtt_buf == 0)? mqtt_buf = 1:mqtt_buf = 0;
					no_count = 0;
				}
				else
				{
					load_data_to_mqtt_buffer(mqtt_buf,no_count,CyFireCount);
					no_count++;
				}
				CyFireCount++;
			}
			clock_gettime(CLOCK_MONOTONIC,&end_tm);
			check_states();
			if(no_count != 0)
			{
				_mqtt.recv_values( mqtt_buf,no_count);
			}
			//LIMT_COUNTER_DATA++;
			(mqtt_buf == 0)? mqtt_buf = 1:mqtt_buf = 0;
			//std::cout<<"OUT OF FIRING COUNT------------------------------------------------------\n";
			if(COUNTER_START)
			{
				RUN_COUNTER_DATA++;
				printf("RUN COUNT UP\n");
				if(FINAL_COUNT_DATA == RUN_COUNTER_DATA)
				{
					FinalBufIndex = BufferIndex;
					COUNTER_START=false;
				}
			}
			if(BufferIndex == 0)
			{
				release_one = true;
			}
			else
			{
				release_two = true;
			}
			if(SINGLE_BUF)
			{
				(BufferIndex == 0)?BufferIndex = 0:BufferIndex = 1;
			}
			else
			{
				(BufferIndex == 0)?BufferIndex = 1:BufferIndex = 0;
			}
			if(FinalBufIndex == BufferIndex)
			{
				CycleCompleted = true;
				STATE = IDLE_STATE;
			}
		}
	}
	sending = false;
}

void LVDT_Mode_Run(){
	if(STATE == RUNNING_STATE){
		struct timespec start_tm;
		clock_gettime(CLOCK_MONOTONIC,&start_tm);
		int no_count = 0,mqtt_buf=0;
		printf("Entering LVDT Mode\n");
		while(!CycleCompleted)
		{
			//printf("Inside LVDT Mode\n");
			if(STATE != RUNNING_STATE)	break;
			if(LVDT_ZERO)
			{
				LVDT_Zero_Set();
				printf("LVDT Homing\n");
				LVDT_ZERO = false;
			}
			clock_gettime(CLOCK_MONOTONIC,&time_cs);
			//UpdatePlantLVDT((getLVDTpos()/5)*3275);
			//if(getLVDTpos() > 55 || getLVDTpos() < -55 ) 	STATE = EMR_STATE;
			SendLVDT();
			if(no_count >= 9)
			{
				Time[mqtt_buf][no_count] = ((float)time_cs.tv_sec - (start_tm.tv_sec)) + ((float)time_cs.tv_nsec/(1'000'000'000) - (float)start_tm.tv_nsec/(1'000'000'000));
				Angle[mqtt_buf][no_count] = getLVDTpos();
				Displacement[mqtt_buf][no_count] = 0;
				Force[mqtt_buf][no_count] = 0;
				_mqtt.recv_values( mqtt_buf,10);
				no_count = 0;

				(mqtt_buf == 0)? mqtt_buf = 1:mqtt_buf = 0;
			}
			else
			{
				Time[mqtt_buf][no_count] = ((float)time_cs.tv_sec - (start_tm.tv_sec)) + ((float)time_cs.tv_nsec/(1'000'000'000) - (float)start_tm.tv_nsec/(1'000'000'000));
				Angle[mqtt_buf][no_count] =  getLVDTpos();
				Displacement[mqtt_buf][no_count] = 0;
				Force[mqtt_buf][no_count] = 0;
				no_count++;
			}
			usleep(1000);
		}
	}
}


//This is a thread
void CS_RUN_MAIN(){
	switch(RUNNING_MODE){
		case PLANT_MODEL:
			Plant_Mode_Run();
			break;
		case LVDT_MODE:
			LVDT_Mode_Run();
			break;
		default:
			break;
	}

	if(LVDT_ZERO)
	{
		printf("LVDT Homing\n");
		LVDT_Zero_Set();
		LVDT_ZERO = false;
	}
}
