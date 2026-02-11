#ifndef __MQTT__
#define __MQTT__

// Include Files here
#include<stdio.h>
#include<iostream>

#include <string>
#include <sstream>
#include <vector>
#include <algorithm>
#include <ctime>
#include <boost/thread.hpp>
#include "mqtt/async_client.h"
#include "mqtt/connect_options.h"
#include "../global.h"

#define ACTION_CONTROL "Action"


class MyCallback : public mqtt::callback {
	private:
		void action_parser(std::string json_val);

	public:
		void message_arrived(mqtt::const_message_ptr msg) override {
			std::cout << "Received message on topic '" << msg->get_topic() << "': " << msg->to_string() << std::endl;
			action_parser(msg->to_string());
		}
};
//Class starts from here

class Mqttsendrecv
{
	private: 
		mqtt::async_client client_;
		MyCallback my_callback;
		MyCallback* callback_;
		std::string subscribe_topic;
		std::string publish_topic;
		std::string string_to_send;
		bool start_heart_beat = false;
		bool data_to_send = false;
		bool concat_data = false;
		bool pattern_over = true;
		bool prev_pattern_over = true;
		bool prev_id_valid = false;
		int buffer;
		void message_publish(std::string data_recv);
		void publish(std::string message);
		void button_feedback();
	//	void device_status();
		void running_status();
		timespec start_hb;
		timespec start_h;
		timespec current_hb;
		timespec current_h;
		timespec one_sec;
		timespec ten_sec;
		timespec live_data_tm;


		std::string steering_string_status();
		std::string isAllPatternCompleted();
		std::string torque_status();
		std::string displacement_status();
		std::string eps_state();
		std::string eps_power();
		std::string gpio_state();
		std::string hbm_steering_state();
		std::string hbm_load_state();
		std::string hbm_linear_state();
		std::string DAC_state() ;
		int count;
		std::string prev_ctrl_str = "";
		bool first_time = true;
		int prev_pattern_ID;
		int prev_sub_ID;
		bool pattern_running=false;
		bool subcycle_running=false;
		bool prev_pattern_running=true;
		bool prev_subcycle_running=true;
		void running_mode_data_parse();

	public:
		Mqttsendrecv(const std::string& serverURI, const std::string& clientId,const std::string& _subscribe_topic);
		void HeartBeatSender();
		std::string Pattern_Repeat_Status();
		std::string SubCycle_Repeat_Status();
//		mqtt::async_client _client_;
		~Mqttsendrecv();
		bool initialization();
		void device_status();
		void firing(bool now);
		bool send_heartbeat(bool start = true);
		void recv_values(int _buffer,int _count); //,const std::string val_four

		void pattern_repeat(bool run){
			pattern_running=run;
		}
		void subcycle_repeat(bool run){
			subcycle_running=run;
		}
};

#endif

