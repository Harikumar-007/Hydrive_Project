#include "global.h"
#include "EthercatManager.h"



//function definition 
void STEERING_STATE_MACHINE(){
		switch(STATE){
			case INIT_STATE:
				STATE = IDLE_STATE;
				std::cout<<"INIT_STATE\n";
				break;
			case EMR_STATE:
				SET_EMR=true;
				std::cout<<"EMR_STATE\n";
				break;
			case UPS_STATE:
				std::cout<<"UPS_STATE\n";
				break;
			case LEARNING_STATE:
				std::cout<<"LEARNING_STATE\n";
				GUI_RUN_MAIN();
				break;
			case RUNNING_STATE:
				std::cout<<"RUNNING_STATE\n";
				break;
			case IDLE_STATE:
				std::cout<<"IDLE_STATE\n";
				LIMITER_MODE = false;
				LIMT_COUNTER_DATA=0;
				IDLE_Ethercat_Check();
				IDLE_pop_fill();
				CycleCompleted = true;
				break;
			case STOP_STATE:
				usleep(1000);
				StopMach();
				usleep(1000);
				STATE = IDLE_STATE;
				std::cout<<"STOP_STATE\n";
				break;
			case PAUSE_STATE:
				std::cout<<"PAUSE_STATE\n";
				break;
			case LOCK_STATE:
				std::cout<<"LOCK_STATE\n";
				break;
			default:
				std::cout<<"Onum illa\n";
				break;
		}
}







