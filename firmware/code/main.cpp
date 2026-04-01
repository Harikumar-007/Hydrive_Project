#include "declare.h"
#include "global.h"
#include "thread.h"

#include <cstring>
#include <stdexcept>
#include <sys/mman.h>
#include <cerrno>
#include <queue>
#include <mutex>
#include <fstream>
std::queue<std::string> log_queue;
std::mutex log_mutex;
extern std::string getCurrentDateTimeWithNanoseconds();
void push_log(const std::string& msg)
	{
	std::string timestamp = getCurrentDateTimeWithNanoseconds();
	std::lock_guard<std::mutex> lock(log_mutex);
	log_queue.push("[" + timestamp + "] " + msg + "\n");
	}
std::thread GUI_task;	//GUI To get JSON Data
std::thread CS_task;	//Control System Thread for Motors
std::thread MQTT_task;	//Mqtt send and recv using TCP
std::thread Ethercat_task;	//Mqtt send and recv using TCP
std::thread Plant_task;	//Plant model thread

task_timing_t GUI_timing   = {0};
task_timing_t CS_timing    = {0};
task_timing_t ECAT_timing  = {0};
task_timing_t MQTT_timing  = {0};
task_timing_t PLANT_timing = {0};
static uint64_t last_print = 0;
uint64_t now = get_time_ns();

// function to be executed by task
/*Handles buffers with respect to control system thread*/
void* GUIThread(void*)
{
	printf("GUI Task\n");
	while(EXECUTE){
		uint64_t start = get_time_ns();
		GUI_RUN_MAIN();
		 uint64_t exec = get_time_ns() - start;
		 TASK_TIMING_UPDATE(GUI_timing, exec, 2'000'000ULL); // 5 ms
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
	gain_update_val();
	return NULL;
}

/*Sends MQTT data to the NERI -->> UI Application*/
void* MQTTThread(void*)
{
	printf("MQTT Task\n");
	while(EXECUTE){
		 uint64_t start = get_time_ns();
		_mqtt.HeartBeatSender();
		 uint64_t exec = get_time_ns() - start;
		 TASK_TIMING_UPDATE(MQTT_timing, exec, 2'000'000ULL); // 5 ms
		usleep(100);
	}
	pthread_exit(NULL);
	return NULL;
}

void* EthercatThread(void*)
{
	printf("Ethercat Task\n");
	while(EXECUTE){
		uint64_t start = get_time_ns();
		Ethercat_Run();
		uint64_t exec = get_time_ns() - start;
		TASK_TIMING_UPDATE(ECAT_timing, exec, 1'000'000ULL); // 1 ms
		usleep(1000);
	}
	pthread_exit(NULL);
	return NULL;

}

void* PlantThread(void*)
{
	printf("plant Task\n");
	while(EXECUTE){
		//Plant_model();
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

void signal_hand(int sig)
{
	MOTOR_ON_SIG 	= true;
	//PRESSURE_ON_SIG	= true;
}

void signal_hand_off(int sig)
{
	MOTOR_OFF_SIG	= true;
	//PRESSURE_OFF_SIG	= true;
}
void signal_solenoid_off(int sig)
{
    SOLENOID_OFF_SIG = true;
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
	signal(SIGUSR1, signal_hand);
	signal(SIGUSR2, signal_hand_off);
	signal(SIGRTMIN, signal_solenoid_off);
	
	gain_update_val();
	if(init_ethercat() != 1)
	{
		ethercat_running	= false;
		ethercat_need_restart	= true;
	}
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
	//thread_create_rt(GUI_task	, 12288, GUIThread, nullptr,60);
	thread_create_rt(CS_task	, 12288, CSThread, nullptr,80);
	thread_create_rt(MQTT_task	, 12288, MQTTThread, nullptr,90);
	thread_create_rt(Ethercat_task	, 12288, EthercatThread, nullptr,99);
	//	thread_create_rt(Plant_task	, 12288, PlantThread, nullptr,95);


	while(EXECUTE){
		/*STATE MACHINE CODE */		
		if(PREV_STATE != STATE){
			PREV_STATE = STATE;
			STEERING_STATE_MACHINE();         
		}
		if(ethercat_need_restart ){
			if(init_ethercat() > 0)
			{
				ethercat_running=true;
				ethercat_need_restart = false;
				emr_checking_ethercat();
			}
			usleep(50000);
		}
		/* EMR-CHECK */
		if(JSON_UPDATED)
		{
			std::cout<<"updating JSON now\n";
			JsonUpdateRunTime();
			JSON_UPDATED = false;
		}
		static uint64_t last_print = 0;
		uint64_t now = get_time_ns();

		/*
		if (now - last_print > 1'000'000'000ULL)
		{
			    printf("\n[TASK TIMING MONITOR]\n");
			    printf("CS     : last %.3f ms | max %.3f ms | miss %u\n",CS_timing.last_ns / 1e6,CS_timing.max_ns  / 1e6,CS_timing.deadline_miss);
	     	            printf("ECAT   : last %.3f ms | max %.3f ms | miss %u\n",ECAT_timing.last_ns / 1e6, ECAT_timing.max_ns  / 1e6, ECAT_timing.deadline_miss);
		            printf("MQTT   : last %.3f ms | max %.3f ms | miss %u\n",MQTT_timing.last_ns / 1e6,MQTT_timing.max_ns  / 1e6,MQTT_timing.deadline_miss);
		            printf("GUI    : last %.3f ms | max %.3f ms | miss %u\n", GUI_timing.last_ns / 1e6, GUI_timing.max_ns  / 1e6,GUI_timing.deadline_miss);
		last_print = now;
		}
		*/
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
