#include "Mqttsendrecv.h"
#include "global.h"
#include "global_02.h"


const std::string client_id2 = "mqtt_cpp2";
const std::string publish_topic2 = "topic/heartbeat-status";
const std::string subscribe_topic2 = "topic/action-control";

bool prev_COUNTER_START = false;

int prev_RUN_COUNTER_DATA	=0;
int prev_LIMT_COUNTER_DATA	=0;
int prev_FINAL_COUNT_DATA	=0;
int prev_LIMIT_COUNT		=0;
static Alarm_t prev_alarm_code = NONE;

#if 0
static std::map<std::string, std::string> convertJsonToKeyValue(const std::string& jsonString) {
	std::map<std::string, std::string> keyValuePairs;
	size_t pos = 0;
	while (pos < jsonString.length()) {
		size_t keyStart = jsonString.find('"', pos) + 1;
		if (keyStart == std::string::npos || keyStart == 0) break; // Check if find failed or reached end
		size_t keyEnd = jsonString.find('"', keyStart);
		if (keyEnd == std::string::npos) break;

		// Find the position of the value
		size_t valueStart = jsonString.find(':', keyEnd) + 2; // Start after the colon and the opening quote
		if (valueStart == std::string::npos || jsonString[valueStart - 1] != '"') break;
		size_t valueEnd = jsonString.find('"', valueStart);
		if (valueEnd == std::string::npos) break;

		// Extract the key and value
		std::string key = jsonString.substr(keyStart, keyEnd - keyStart);
		std::string value = jsonString.substr(valueStart, valueEnd - valueStart);

		// Insert into map
		keyValuePairs[key] = value;


		// Move to the next position
		pos = valueEnd + 1;
	}

	return keyValuePairs;
}
#endif

std::map<std::string, std::string> parseLooseFormat(const std::string& input)
{
    std::map<std::string, std::string> result;

    if (input.size() >= 2 && input.front() == '{' && input.back() == '}')
    {
        std::string content = input.substr(1, input.size() - 2);

        size_t colonPos = content.find(':');
        if (colonPos != std::string::npos)
        {
            std::string key = content.substr(0, colonPos);
            std::string value = content.substr(colonPos + 1);

            key.erase(remove_if(key.begin(), key.end(), ::isspace), key.end());
            value.erase(remove_if(value.begin(), value.end(), ::isspace), value.end());

            result[key] = value;
        }
    }

    return result;
}

static std::map<std::string, std::string> convertJsonToKeyValue(const std::string& jsonString) {
	std::map<std::string, std::string> keyValuePairs;
	size_t pos = 0;

	while (pos < jsonString.length()) {
		size_t keyStart = jsonString.find('"', pos);
		if (keyStart == std::string::npos) break;
		size_t keyEnd = jsonString.find('"', keyStart + 1);
		if (keyEnd == std::string::npos) break;

		std::string key = jsonString.substr(keyStart + 1, keyEnd - keyStart - 1);

		size_t colonPos = jsonString.find(':', keyEnd);
		if (colonPos == std::string::npos) break;


		size_t valueStart = colonPos + 1;
		while (valueStart < jsonString.length() && std::isspace(jsonString[valueStart])) {
			valueStart++;
		}

		if (jsonString[valueStart] != '"') break;
		size_t valueEnd = jsonString.find('"', valueStart + 1);
		if (valueEnd == std::string::npos) break;

		std::string value = jsonString.substr(valueStart + 1, valueEnd - valueStart - 1);
		keyValuePairs[key] = value;

		pos = valueEnd + 1;
	}
	return keyValuePairs;
}

std::string getCurrentDateTimeWithNanoseconds() {
	auto now = std::chrono::system_clock::now();
	std::time_t now_c = std::chrono::system_clock::to_time_t(now);
	std::tm now_tm = *std::localtime(&now_c);

	auto nano = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count() % 1000;

	std::ostringstream oss;
	oss << std::put_time(&now_tm, "%Y-%m-%dT%H:%M:%S") << '.' << std::setw(3) << nano ;
	return oss.str();
}


std::string button_feedback_str(){
	switch(CONTROL_feedback){
		case POWER_OFF_C:
			return "POWER_OFF";
		case IDLE_C:
			return "IDLE";
		case RESET_C:
			return "RESET";
		case EMR_SW_C:
			return "EMR_SW";
		case EMR_STOP_C:
			return "EMR_STOP";
		case STOP_C:
			return "STOP";
		default:
			return "0";
	}
}


void Mqttsendrecv::button_feedback(){ 
	if(prev_ctrl_str != button_feedback_str()){
		std::string feedback = "{\"Feedback\": \"" + button_feedback_str() + "\"}";
		prev_ctrl_str = button_feedback_str();

		// Publish control feedback to the  MQTT topic
		client_.publish("button-feedback", feedback);
	}

}

std::string Mqttsendrecv::isAllPatternCompleted(){
	if(!pattern_over){
		return "\"STOP\"";

	}
	else{
		return "\"RUNNING\"";
	}
}

std::string machine_to_str(MACHINE_t mch)
{
	switch(mch)
	{
		case ON_M:
			return "ON";
		case OFF_M:
			return "OFF";
	}
	return "";
}

std::string ethercat_to_str(EtherCAT_t ethcat)
{
	switch(ethcat)
	{
		case SAFE_OP:
			return "SAFE_OP";
		case OPERATIONAL:
			return "OPERATIONAL";
		case RUNNING:
			return "RUNNING";
	}
	return "";

}

std::string emr_updater(){
	if(STATE == EMR_STATE && (Oil_Filter != ON_M && Oil_Level != ON_M && Oil_Temperature != ON_M && Oil_Current != ON_M &&Error_SW != ON_M))
	{ 
		printf("EMR\n");
		return "ON";
	}
	else
	{
		return "OFF";
	}
}


std::string reset_updater(){
	if(STATE == EMR_STATE)
	{
		return "OFF";
	}
	else
	{
		return "ON";
	}
}


std::string SIM_MODE_DECIDER()
{
	if(RUNNING_MODE == PLANT_MODEL)
	{
		return "OFF";
	}
	else
	{
		return "OFF";
	}
}

std::string REAL_MODE_DECIDER()
{
	if(RUNNING_MODE == LVDT_MODE)
	{
		return "ON";
	}
	else
	{
		return "ON";
	}
}

std::string Limiter_ck()
{
	if(LIMITER_IP == ON_M){
		return "True";
	}else if(LIMITER_IP == OFF_M){
		return "False";
	}
}

static std::string beckhoff_to_str(Beckhoff_t status)
{
	return (status == OK) ? "OK" : "FAILED";
}

static std::string alarm_to_str(Alarm_t alarm_code)
{
	switch(alarm_code)
	{
		// Alarm for general
		case NONE:
			return "NONE";
		case AL001:
			return "AL001";
		case AL002:
			return "AL002";
		case AL003:
			return "AL003";
		case AL004:
			return "AL004";
		case AL005:
			return "AL005";

			// Alarm for Ethercat
		case EC001:
			return "EC001";
		case EC002:
			return "EC002";
		case EC003:
			return "EC003";

			// Alarm for LVDT 
		case POS001:
			return "POS001";
		case POS002:
			return "POS002";
		case POS003:
			return "POS003";
		case POS004:
			return "POS004";

			// Alarm for LOADCELL 
		case FOR001:
			return "FOR001";
		case FOR002:
			return "FOR002";
		case FOR003:
			return "FOR003";
		case FOR004:
			return "FOR004";
	        case TEM001:
    			return "TEM001";

			//EMR STATE
		case EMR001:
    			return "EMR001";
	}
	return "";
}


void Mqttsendrecv::device_status()
{

	if (Alarm_code != prev_alarm_code)
	{
		std::string alarm_json = "{\"ALARM_CODE\":\"" + alarm_to_str(Alarm_code) + "\"}";
		client_.publish("sensors/alarm", alarm_json);
		prev_alarm_code = Alarm_code;
	}
	std::string devicestatus =
		"{"
		"\"Motor\":\""        + machine_to_str(Motor) +
		"\",\"Pressure\":\""   + machine_to_str(Pressure) +
		"\",\"LVDT\":\""       + machine_to_str(LVDT) +
		"\",\"Encoder\":\""    + machine_to_str(Encoder) +
		"\",\"Load-Cell\":\""  + machine_to_str(Load_Cell) +
		"\",\"Actuator\":\""   + machine_to_str(Actuator) +
		"\",\"Oil-Filter\":\""+ machine_to_str(Oil_Filter) +
		"\",\"Oil-Level\":\""+ machine_to_str(Oil_Level) +
		"\",\"Oil-Temperature\":\""+ machine_to_str(Oil_Temperature) +
		"\",\"Temperature_Value\":\""+ std::to_string(CURRENT_TEMPERATURE) +
		"\",\"Oil-Current\":\""+ machine_to_str(Oil_Current) +
		"\",\"Alarm\":\""+ emr_updater() +
		"\",\"EMR\":\""+ emr_updater() +
		"\",\"Reset\":\""+ reset_updater() +
		"\",\"Error-Input\":\""+ machine_to_str(Error_SW) +
		"\",\"Power-Input\":\"ON" +
		"\",\"Limiter-Input\":\""+ Limiter_ck() +
		"\",\"Over-Current\":\""+ machine_to_str(Oil_Current) +
		"\",\"LVDT-REAL\":\""+ machine_to_str(LVDT) +
		"\",\"ALARM_CODE\":\""+ alarm_to_str(Alarm_code) +
		"\",\"EK1100\":\""+ beckhoff_to_str(EK1100_Status) +
		"\",\"EL1409\":\""+ beckhoff_to_str(EL1409_Status) +
		"\",\"EL5101\":\""+ beckhoff_to_str(EL5101_Status) +
		"\",\"EL4134\":\""+ beckhoff_to_str(EL4134_Status) +
		"\",\"EL3008\":\""+ beckhoff_to_str(EL3008_Status) +
		"\",\"EL2008_1\":\""+ beckhoff_to_str(EL2008_1_Status) +
		"\",\"EL5072\":\""+ beckhoff_to_str(EL5072_Status) +
		"\",\"EL6001\":\""+ beckhoff_to_str(EL6001_Status) +
		"\",\"EL2008_2\":\""+ beckhoff_to_str(EL2008_2_Status) +
		"\",\"EL9512\":\""+ beckhoff_to_str(EL9512_Status) +
		"\",\"EL3356\":\""+ beckhoff_to_str(EL3356_Status) +
                "\",\"LC_Value\":\"" + std::to_string(getLoad()) +
                "\",\"ST\":\"" + std::to_string(idle_st) +
		"\",\"DY\":\"" + std::to_string(Amp) +
		//"\",\"PV_Count\":\""+ PV_Status +
		 "\",\"PV_Count\":\"" + std::to_string(PV_Status) +

		 "\"}";

		client_.publish("sensors/status", devicestatus);
}

std::string Mqttsendrecv::Pattern_Repeat_Status(){
	if(pattern_running){
		return "\"RUNNING\"";
	}
	else{
		return "\"COMPLETED\"";
	}
}
std::string Mqttsendrecv::SubCycle_Repeat_Status(){
	if(subcycle_running){
		return "\"RUNNING\"";
	}
	else{
		return "\"COMPLETED\"";
	}
}

//("Running":"true","Count_Start":"true","Limit_Count":10,"PV_Count":"10")

std::string CountStart(bool state){
	if(state){
		return "true";
	}else{
		return "false";
	}
}

std::string running_state(){
	if(STATE == RUNNING_STATE){
		return "true";
	}else{
		return "false";
	}
}

std::string prev_data,data;

void Mqttsendrecv::running_status() {
	if(COUNTER_START != prev_COUNTER_START || LIMT_COUNTER_DATA != prev_LIMT_COUNTER_DATA || RUN_COUNTER_DATA != prev_RUN_COUNTER_DATA ||(PREV_STATE != STATE && STATE == RUNNING_STATE))
	{
		prev_COUNTER_START = COUNTER_START;
		prev_LIMT_COUNTER_DATA = LIMT_COUNTER_DATA; 
		prev_RUN_COUNTER_DATA = RUN_COUNTER_DATA;

		data="{\"Running\":\""+running_state()+"\",\"Count_Start\":\"" + CountStart(COUNTER_START)+"\",\"Limit_Count\":\""+ std::to_string(LIMT_COUNTER_DATA)+"\",\"PV_Count\":\"" +std::to_string(RUN_COUNTER_DATA)+"\",\"LC_Value\":\"" +std::to_string(getLoad()) + "\"}";
		if(data != prev_data)
		{
			client_.publish("Running-status", data);
			//std::cout<<"RUN_COUNTER:: " << std::to_string(RUN_COUNTER_DATA)<<std::endl;
			prev_data = data;
		}
	}
}


//{"test_status": "stop", "feedback": "Distance"}
//
void MyCallback::action_parser(std::string json_val){
	std::cout<<"Message is ::"<<json_val<<"\n";
	std::map<std::string, std::string> keyValuePairs = convertJsonToKeyValue(json_val);
	for (const auto& pair : keyValuePairs)
	{
		std::cout << "Key: " << pair.first << ", Value: " << pair.second << std::endl;
		
		if(pair.first == "test_status")
		{
			if(pair.second == "start")
			{
				STATE = LEARNING_STATE;
			}
			if(pair.second == "stop" && STATE != EMR_STATE)
			{

				STATE = STOP_STATE;
			}
		}
		if(pair.first == "feedback")
		{
			if(pair.second != "")
			{
				feedback_file = pair.second;
			}
		}
		if(pair.first == "limit_count")
		{
			if(pair.second != "")
			{
				LIMIT_COUNT = std::stoi(pair.second);
				printf("[DEBUG] New Limit Count Received: %d\n", LIMIT_COUNT);
			}
		}
    		if(pair.first == "force_pu_plus")
	       	{
      			if(pair.second != "") PU_plus = std::stof(pair.second); 
    		}
    		if(pair.first == "force_pu_minus") 
		{
        		if(pair.second != "") PL_plus = std::stof(pair.second); 
    		}
    		if(pair.first == "force_lu_plus")
	       	{
        		if(pair.second != "") PU_minus = std::stof(pair.second); 
    		}
    		if(pair.first == "force_lu_minus")
	       	{
        		if(pair.second != "") PL_minus = std::stof(pair.second); 
    		}
		  if(pair.first == "feedback" && pair.second == "Force")
       		 {
            		feedback_file  = "Force";
            		FOR_PU_PLUS    = true;   // ✅ enable upper positive limit check
            		FOR_PU_MINUS   = true;   // ✅ enable upper negative limit check
            		FOR_LU_PLUS    = false;  // set true if lower limit also needed
            		FOR_LU_MINUS   = false;
            		printf("[DEBUG] Force mode selected: FOR flags enabled\n");
       		 }
   		 if(pair.first == "limiter_status" && pair.second == "True")
		 {
        	  LIMITER = true;
       		  LIMITER_MODE = true; 
    		}
		if(pair.first == "limiter_status")
		{
			if(pair.second != "")
			{
				std::cout<<"Inside Limiter\n";
				if(pair.second == "True")
				{
					std::cout<<"Limiter true\n";
					LIMITER = true;
					push_log("[LIMITER] Limiter Exit Triggered - Test Stopped. Alarm and Reset indicators active. [Progress: " + std::to_string(RUN_COUNTER_DATA) + " / " + std::to_string(LIMT_COUNTER_DATA) + "]");
				}
				if(pair.second == "False")
				{
					std::cout<<"Limiter false\n";
					LIMITER = false;
				}
			}
		}
		if(pair.first == "lvdt_data")
		{
			if(pair.second == "0")
			{
				printf("Print 0 set \n");
				LVDT_ZERO	=	true;
			}
		}
		if(pair.first == "dis_pu_minus")
		{
			if(pair.second == "")
			{
				DIS_PU_MINUS = false;
			}else{
				DIS_PU_MINUS = true;
			}
		}
		if(pair.first == "dis_lu_plus")
		{
			if(pair.second == "")
			{
				DIS_LU_PLUS = false;
			}else{
				DIS_LU_PLUS = true;
			}
		}
		if(pair.first == "dis_pu_plus")
		{
			if(pair.second == "")
			{
				DIS_PU_PLUS = false;
			}else{
				DIS_PU_PLUS = true;
			}
		}
		if(pair.first == "dis_lu_minus")
		{
			if(pair.second == "")
			{
				DIS_LU_MINUS = false;
			}else{

				DIS_LU_MINUS = true;
			}
		}
		
		if(pair.first == "lc_data")
		{
			if(pair.second == "0")
			{
				printf("LC 0 set \n");
				LC_ZERO	=	true;
			}
			else if(pair.second == "True" ||pair.second == "true")
			{
				El3356_tare();
			}
		}
		if(pair.first == "stop_mode")
		{
			if(pair.second != "")
			{
				if(pair.second == "Pressure Release")
				{
					PRESSURE = false;
				}
				if(pair.second == "Pressure Hold")
				{
					PRESSURE = true;
				}
			}
		}
		if(pair.first == "stop_preset")
		{
			//feedback_file = pair.second;
		}
		if(pair.first == "set_count")
		{
			if(pair.second != "")
			{
				FINAL_COUNT_DATA = std::stoi(pair.second);
				prev_FINAL_COUNT_DATA = std::stoi(pair.second);
			}
		}

		if((pair.first == "Updated"||pair.first == "update" ) && STATE == RUNNING_STATE)
		{
			if(pair.second == "Distance" || pair.second == "Force")
			{
				std::cout<<"updating JSON\n";
				JSON_UPDATED = true;
			}
		}
		if(pair.first == "counter_status")
		{
			if(pair.second == "True")
			{
				COUNTER_START = true;
				//RUN_COUNTER_DATA = 0;
			}
			if(pair.second == "False")
			{
				std::cout<<"Counter False\n";
				COUNTER_START = false;
				COUNTER_RUNNING = false;
				//PV_Status = 0;
				//RUN_COUNTER_DATA = 0;
			}
		}
		if(pair.first.find("LVDT_User_gain") != std::string::npos)
		{
			printf("msg got\n");
			if(pair.second != "")
			{
				LVDT_User_gain = std::stof(pair.second);
				std::cout<<"LVDT_User_gain "<<LVDT_User_gain<<"\n";
				//GAIN_UPDATE = true;
				//std::cout << "MQTT RECEIVED GAIN JSON: " << json_val << std::endl;
			}
		}
		if(pair.first.find("LC_User_gain") != std::string::npos)
		{
			if(pair.second != "")
			{
				LC_User_gain = std::stof(pair.second);
				std::cout<<"LC_User_gain "<<LC_User_gain<<"\n";
			}
		}

	}
		

	if(json_val == "gain_updated" || json_val == "\"gain_updated\"")
	{
		std::cout<<"Update the gain\n\n\n";
		GAIN_UPDATE = true;
	}

	if(json_val == "counter_status" || json_val == "\"counter_status\"")
	{
		std::cout<<"Counter Start\n\n\n";
		//COUNTER_START = true;
	}
	if(json_val == "start" || json_val == "\"start\"")
	{
		STATE = LEARNING_STATE;
	}
	if(json_val == "stop"|| json_val == "\"stop\"")
	{
		STATE = STOP_STATE;
	}/*
	    if(json_val == "Distance" || json_val == "\"Distance\"")
	    { 
	    STATE = RUNNING_STATE;
	    }
	    if(json_val == "Force" || json_val == "\"Force\"")
	    {
	    STATE = RUNNING_STATE;
	    }*/
}


Mqttsendrecv::Mqttsendrecv(const std::string& serverURI, const std::string& clientId,const std::string& _subscribe_topic)
	: client_(serverURI, clientId),subscribe_topic(_subscribe_topic)//,_client_("tcp://localhost:1884", "mqtt_cpp")
{

	if(initialization()){
		client_.set_callback(my_callback);
	}
	one_sec.tv_sec = 1;
	one_sec.tv_nsec = 0;

	ten_sec.tv_sec = 10;
	ten_sec.tv_nsec = 0;

}

Mqttsendrecv::~Mqttsendrecv()
{
	client_.unsubscribe(subscribe_topic)->wait();
	client_.stop_consuming();
	client_.disconnect()->wait();
}

bool Mqttsendrecv::initialization(){
	try {
		mqtt::connect_options conn_opts;
		conn_opts.set_keep_alive_interval(10);
		conn_opts.set_clean_session(true);

		client_.connect(conn_opts)->wait();
		client_.subscribe(subscribe_topic, 1)->wait();
		std::cout << "Subscribed to topic: " << subscribe_topic << std::endl;
		return true;

	} catch (const mqtt::exception& e) {
		std::cerr << "Error: " << e.what() << std::endl;
		return false;
	}
	printf("Mqttsendrecv Initialization\n");
	return true;
}

void Mqttsendrecv::running_mode_data_parse(){
	std::stringstream angle,stream_time,sv,torque;
	for(int i =0;i<count;i++)
	{
		if(i == (count-1))
		{
			sv << std::to_string(Angle[buffer][i]);
			stream_time << std::to_string(Time[buffer][i]);
			angle << std::to_string(Displacement[buffer][i]);
			torque << std::to_string(Force[buffer][i]);
		}
		else
		{
			sv << std::to_string(Angle[buffer][i])<<",";
			stream_time << std::to_string(Time[buffer][i])<<",";
			angle << std::to_string(Displacement[buffer][i])<<",";
			torque << std::to_string(Force[buffer][i])<<",";
		}
	}
	clock_gettime(CLOCK_MONOTONIC,&live_data_tm);
	std::string ANGLE = angle.str();
	std::string string_time = stream_time.str();
	std::string SV = sv.str();
	std::string Torque = torque.str();
	std::string str_pub = "{\"time\":[" + string_time + "]"+
		",\"wave_1\":[" + SV  		+"]"+                     // Set value
		",\"wave_2\":[" + Torque	+"]"+		          // Force 
		",\"wave_3\":[" + ANGLE 	+"]}";		  	  // Distance
	//std::cout << str_pub<<"\n";
	mqtt::message_ptr pubmsg = mqtt::make_message( "wave/data", str_pub);
	client_.publish(pubmsg)->wait();
        push_log("[WAVE_DATA] Feedback Source: " + feedback_file + " | Progress: [" + std::to_string(RUN_COUNTER_DATA) + "/" + std::to_string(LIMT_COUNTER_DATA) + "] | Data: " + str_pub);
 //}

}

void Mqttsendrecv::HeartBeatSender(){
	try
	{
		if(start_heart_beat){
			try {
				clock_gettime(CLOCK_MONOTONIC, &current_hb);
				if((current_hb.tv_sec -  start_hb.tv_sec) > 1){
					const std::string message_to_publish = "{\"Heart-beat\":\"Alive\"}";
					mqtt::message_ptr pubmsg = mqtt::make_message( "Heart-beat", message_to_publish);
					client_.publish(pubmsg)->wait();
					clock_gettime(CLOCK_MONOTONIC, &start_hb);
				}
			} catch (const mqtt::exception& e) {
				std::cerr << "Error: " << e.what() << std::endl;
			}catch(...){
				std::cout<<"UNKNOWN SEND ERROR"<<std::endl;
				printf(" UNKNOWN SEND ERROR\n");
			}
		}

		clock_gettime(CLOCK_MONOTONIC, &current_h);
		if((current_h.tv_sec -  start_h.tv_sec) > 1)
		{
			device_status();
			clock_gettime(CLOCK_MONOTONIC, &start_h);
		}
		running_status();
		button_feedback();
		if(PREV_JOG_VALUE != JOG_VALUE && ((JOG_VALUE - PREV_JOG_VALUE)) > -65500 && ((JOG_VALUE - PREV_JOG_VALUE)) < 65500 )
		{
			Encoder		=	ON_M;
			const std::string message_to_publish = "{\"knob_pu+\":\""+ std::to_string((float)(JOG_VALUE - PREV_JOG_VALUE)/100)+ "\"}";
			//std::cout<<message_to_publish<<"\n";
			mqtt::message_ptr pubmsg = mqtt::make_message( "encoder_data", message_to_publish);
			client_.publish(pubmsg)->wait();
			//	printf("\t ENC_ VALUE = %d\t JOG_VALUE = %d\t PREV_JOG_VALUE = %d\t \n",JOG_VALUE-PREV_JOG_VALUE, JOG_VALUE, PREV_JOG_VALUE);
			PREV_JOG_VALUE = JOG_VALUE;
		}else if(PREV_JOG_VALUE != JOG_VALUE){	PREV_JOG_VALUE = JOG_VALUE;}

		if(concat_data)
		{
			running_mode_data_parse();
			concat_data=false;
		}
	}
	catch(const std::exception& e)
	{
		std::cout<<e.what();
		printf("Mqtt thread\n");
	}
}

bool Mqttsendrecv::send_heartbeat(bool start)
{
	start_heart_beat = start;
	return true;
}

void Mqttsendrecv::message_publish(std::string data_recv)
{
	data_to_send = true;
	string_to_send = data_recv;
}


void Mqttsendrecv::firing(bool now){
	pattern_over= now;
}

void Mqttsendrecv::recv_values(int _buffer,int _count){
	concat_data = true;
	count = _count;
	buffer = _buffer;
}
void ProcessAlarm()
{
	if (Alarm_code == NONE)
		return;

	STATE = EMR_STATE; // enters the system to emr when alarm code !=none
	SET_EMR = true;
	Motor        = OFF_M;
	Pressure     = OFF_M;
	Encoder      = OFF_M;
	LVDT         = OFF_M;
	Load_Cell    = OFF_M;
	Actuator     = OFF_M;
	Oil_Filter   = OFF_M;
	Oil_Level    = OFF_M;
	Oil_Temperature = OFF_M;
	Oil_Current  = OFF_M;
	digi_out |= 4;   // EMR LED
	digi_out |= 8;   // RESET LED

	printf("[ALARM TRIGGERED] → %s → System entered EMR_STATE\n",alarm_to_str(Alarm_code).c_str());
	push_log("[ALARM TRIGGERED] -> " + alarm_to_str(Alarm_code) + " -> System entered EMR_STATE (EMR Pressed)");
}

