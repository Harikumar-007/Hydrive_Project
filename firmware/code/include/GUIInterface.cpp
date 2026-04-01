#include "../global.h"
#include <cstring>
#include <boost/math/interpolators/cardinal_cubic_b_spline.hpp>

int BufVal = 0;
bool firsttime = true;

boost::math::interpolators::cardinal_cubic_b_spline<float> spline_AC;



void parse_the_cycles(int Signal){
	int Cycle = 0;
	while(Cycle < masterCycle.wavePatternSC[Signal].subCycleMax)
	{
		std::cout<<"STATE = "<<STATE<<"\n";
		if(STATE != LEARNING_STATE && STATE != RUNNING_STATE){
			std::cout<<"STATE = "<<STATE<<"\n";
			break;
		}
		if(release_one){
			memset((*(CV_Angle + 0)), 0, (sizeof(CV_Angle) / 2));
			//memset((*(LC_Force + 0)), 0, (sizeof(LC_Force) / 2));
			//memset((*(LV_Dista + 0)), 0, (sizeof(LV_Dista) / 2));
			std::cout<<"Parsing the Data for SubCycle for Buffer 0\n";
			std::vector<float> buff_01_cv;
			GUIConnect_obj.ParseJsonUpdateBuffer(0, masterCycle.wavePatternSC[Signal].subCycleGId[Cycle],&buff_01_cv);
			Cycle++;
			BufVal = 0;
			release_one = false;
			if(Cycle == masterCycle.wavePatternSC[Signal].subCycleMax)
			{
				std::cout<<"INto first buff\n";
				SINGLE_BUF = true;
				release_one = false;
				release_two = false;
				STATE = RUNNING_STATE;
				break;
			}
		}
		if(release_two){
			memset((*(CV_Angle + 1)), 0, (sizeof(CV_Angle) / 2));
			//memset((*(LC_Force + 1)), 0, (sizeof(LC_Force) / 2));
			//memset((*(LV_Dista + 1)), 0, (sizeof(LV_Dista) / 2));
			std::cout<<"Parsing the Data for SubCycle for Buffer 1\n";
			std::vector<float> buff_02_cv;
			GUIConnect_obj.ParseJsonUpdateBuffer(1, masterCycle.wavePatternSC[Signal].subCycleGId[Cycle],&buff_02_cv);
			Cycle++;
			BufVal = 1;
			release_two = false;
		}

		if(COUNTER_START)
		{

		}

		if(firsttime)
		{
			STATE = RUNNING_STATE;
			std::cout<<"Going to put it to running Mode\n";
			firsttime = false;
		}
		usleep(100);
	}
}

void JsonUpdateRunTime()
{
	std::vector<float> buff_02_cv;
	std::cout<<"BufferIndex = "<<BufferIndex<<"\n";
	if(BufferIndex == 0)
	{
		printf("updating bufindex 1\n");
			GUIConnect_obj.ParseJsonUpdateBuffer(1, 1,&buff_02_cv);
	}
	if(BufferIndex == 1)
	{
		printf("updating bufindex 0\n");
			GUIConnect_obj.ParseJsonUpdateBuffer(0, 1,&buff_02_cv);
	}
	UpdatedBuffindex = true;
}


void GUI_RUN_MAIN(){
	if(STATE == LEARNING_STATE)
	{
			std::vector<float> buff_02_cv;
			GUIConnect_obj.ParseJsonUpdateBuffer(0, 1,&buff_02_cv);
			GUIConnect_obj.ParseJsonUpdateBuffer(1, 1,&buff_02_cv);
			BufferIndex = 0;
			if(LIMITER)
			{
				GUIConnect_obj.ReadLimitJSON();
				LIMITER = false;
				LIMITER_MODE = true;
			}
			if(BIAS_MODE)
			{
				STATE = BIAS_STATE;
			}
			else
			{
				STATE = RUNNING_STATE;
			}
			SINGLE_BUF = true;
			CycleCompleted = false;

#if 0
		int SignalMaxCount = GUIConnect_obj.ParseMasterCycle();
		GUIConnect_obj.ParseSignals(SignalMaxCount);
		int SignalCount =0;
		CycleCompleted = false;
		while(STATE == LEARNING_STATE || STATE == RUNNING_STATE)
		{
			int SignalRepatCount = 0;
			while(SignalRepatCount < masterCycle.wPatternRepeatCount[SignalCount])
			{
				//Parse the Cycles of Waves here
				parse_the_cycles(SignalCount);
				SignalRepatCount++;
			}
		}
		while(!CycleCompleted)
		{
			if(STATE != RUNNING_STATE && STATE != LEARNING_STATE)	break;
			if(COUNTER_START)
			{
				if(RUN_COUNT_DATA >= FINAL_COUNT_DATA)
				{
					FinalBufIndex = BufVal;
				}
			}
			usleep(100);
		}
	}
#endif
}
	firsttime = true;
}
