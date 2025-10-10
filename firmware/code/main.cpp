


#include "declare.h"
#include "global.h"
#include "thread.h"

#include <cstring>
#include <stdexcept>
#include <sys/mman.h>
#include <cerrno>


std::thread GUI_task;	//GUI To get JSON Data
std::thread CS_task;	//Control System Thread for Motors
std::thread MQTT_task;	//Mqtt send and recv using TCP
std::thread Ethercat_task;	//Mqtt send and recv using TCP
std::thread Plant_task;	//Plant model thread

// function to be executed by task
/*Handles buffers with respect to control system thread*/
void* GUIThread(void*)
{
	printf("GUI Task\n");
	while(EXECUTE){
		GUI_RUN_MAIN();
		usleep(1000);
	}
	pthread_exit(NULL);
	return NULL;
}


/*Data handling and PID error corrections*/
void* CSThread(void*)
{
	printf("CS Task\n");
	while(EXECUTE){
		CS_RUN_MAIN();
		usleep(1000);
	}
	pthread_exit(NULL);
	return NULL;
}

/*Sends MQTT data to the NERI -->> UI Application*/
void* MQTTThread(void*)
{
	printf("MQTT Task\n");
	while(EXECUTE){
		_mqtt.HeartBeatSender();
		usleep(100);
	}
	pthread_exit(NULL);
	return NULL;
}

void* EthercatThread(void*)
{
	printf("Ethercat Task\n");
	while(EXECUTE){
		Ethercat_Run();
		usleep(1000);
	}
	pthread_exit(NULL);
	return NULL;

}

void* PlantThread(void*)
{
	printf("plant Task\n");
	while(EXECUTE){
		Plant_model();
		usleep(250);
	}
	pthread_exit(NULL);
	return NULL;

}

void signal_handler(int sig)
{
    EXECUTE = false;
    printf("Killing things %d\n",sig);
    usleep(250000);
}

void LockMemory() {
    int ret = mlockall(MCL_CURRENT | MCL_FUTURE);
    if (ret) {
        throw std::runtime_error{std::strerror(errno)};
    }
        std::cout << "Memory locked (no swapping allowed)" << std::endl;

}


int main(){
       
	LockMemory();   // lock memory for RT safety

    	//rt_print_init(1);
	std::cout << "STARTING STEERING TEST BENCH \n";
    	signal(SIGTERM, signal_handler);
    	signal(SIGKILL, signal_handler);
    	signal(SIGINT, signal_handler);
	init_ethercat();
	/**
	 *GUIThread 		-->>rt
	 *ControlThread		-->>rt
	 *MQTTThread		-->>rt
	 *
	 *
	 */

	/* Create task
	 * Arguments: &task,name,stack size (0=default),priority,mode (FPU, start suspended, ...)
	 */
	usleep(900*1000);
	thread_create_rt(GUI_task	, 12288, GUIThread, nullptr,60);
	thread_create_rt(CS_task	, 12288, CSThread, nullptr,80);
	thread_create_rt(MQTT_task	, 12288, MQTTThread, nullptr,90);
	thread_create_rt(Ethercat_task	, 12288, EthercatThread, nullptr,99);
	thread_create_rt(Plant_task	, 12288, PlantThread, nullptr,95);


	while(EXECUTE){
		/*STATE MACHINE CODE */		
		if(PREV_STATE != STATE){
			PREV_STATE = STATE;
			STEERING_STATE_MACHINE();         
		}
		/* EMR-CHECK */
		emr_checker();
		usleep(250000);   
	}
	return 0;
}

std::string exec(const char *cmd)
{
	std::array<char, 2048> buffer;
	std::string result;
	std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(cmd, "r"), pclose);
	if (!pipe)
	{
		throw std::runtime_error("popen() failed!");
	}
	while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr)
	{
		result += buffer.data();
	}
	if (!result.empty() && result[result.length() - 1] == '\n')
	{
		result.erase(result.length() - 1);
	}
	return result;
}


void emr_checker()
{
	emr_checking_ethercat();
}
