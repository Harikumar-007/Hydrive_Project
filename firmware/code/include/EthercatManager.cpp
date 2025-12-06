#include "../global.h"
#include "EthercatManager.h"
/****************************************************************************/
#define RESOLUTION	3250
#include <fstream>


/****************************************************************************/
int16_t A0_Temp = 0;
int16_t A1_Temp = 0;
int16_t A2_Temp = 0;
int16_t A3_Temp = 0;
int16_t A4_Temp = 0;
int16_t a1_Temp = 0;
int16_t a2_Temp = 0;
int16_t a3_Temp = 0;
int16_t a4_Temp = 0;
static int LVDT_VAL;
byte_to_bit_t byte_to_bit,byte_to_bit_op;
// EtherCAT
static ec_master_t *master = NULL;
static ec_master_state_t master_state = {};

static ec_domain_t *domain1 = NULL;
static ec_domain_state_t domain1_state = {};


static ec_slave_config_t *sc = NULL;
static ec_slave_config_state_t sc_ana_in_state = {};

/****************************************************************************/

int LVDT_HOMING_POS=0;

// process data
static uint8_t *domain1_pd = NULL;


#define VENDOR_ID       	0x00000002  // Beckhoff
#define PRODUCT_CODE_01    	0x03ec3052  //EL1004 
#define PRODUCT_CODE_02    	0x07d43052  //EL2004

std::string filename = "/opt/yata_neri/Cycles/lvdt_zero.txt";

static unsigned int ch1_inp = 0;
static unsigned int ch5_out = 0;

/*Analog input*/
static unsigned int an_in_ch1_out = 0;
static unsigned int an_in_ch2_out = 0;
static unsigned int an_in_ch3_out = 0;
static unsigned int an_in_ch4_out = 0;
static unsigned int an_in_ch5_out = 0;
static unsigned int an_in_ch6_out = 0;
static unsigned int an_in_ch7_out = 0;
static unsigned int an_in_ch8_out = 0;
static unsigned int lvdt_pos	  = 0;	
/*Analog input*/


static unsigned int ecat_01_1 = 0;
static unsigned int ecat_01_2 = 0;
static unsigned int ecat_02_1 = 0;
static unsigned int ecat_02_2 = 0;
static unsigned int ecat_03_1 = 0;
static unsigned int ecat_03_2 = 0;
static unsigned int ecat_04_1 = 0;
static unsigned int ecat_04_2 = 0;
static unsigned int ecat_05_1 = 0;
static unsigned int ecat_05_2 = 0;
static unsigned int ecat_06_1 = 0;
static unsigned int ecat_06_2 = 0;
static unsigned int ecat_07_1 = 0;
static unsigned int ecat_07_2 = 0;
static unsigned int ecat_08_1 = 0;
static unsigned int ecat_08_2 = 0;

static unsigned int encoder_status = 0;
static unsigned int encoder_values = 0;
static unsigned int encoder_latch  = 0;

static unsigned int encoder_ctrl   = 0;
static unsigned int encoder_value  = 0;
static unsigned int set_position_done  = 0;
static unsigned int lvdt_send  = 0;
static unsigned int lvdt_set  = 0;




static volatile bool run = true;
const static ec_pdo_entry_reg_t domain_regs[] = {
	{0, 1, VENDOR_ID, 0x05813052, 0x6000, 0x01, &ch1_inp		,0},
	/*Encode Values*/
	{0, 2, VENDOR_ID, 0x13ed3052, 0x7000, 0x01, &encoder_ctrl 	,0},
	{0, 2, VENDOR_ID, 0x13ed3052, 0x7000, 0x02, &encoder_value	,0},
	{0, 2, VENDOR_ID, 0x13ed3052, 0x6000, 0x01, &encoder_status	,0},
	{0, 2, VENDOR_ID, 0x13ed3052, 0x6000, 0x02, &encoder_values	,0},
	{0, 2, VENDOR_ID, 0x13ed3052, 0x6000, 0x03, &encoder_latch	,0},
	/*Encode Values*/
	{0, 3, VENDOR_ID, 0x07d83052, 0x7000, 0x01, &ch5_out		,0},
	/*Analog EL3008 in Input*/
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6000, 0x11, &an_in_ch1_out	,0},
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6010, 0x11, &an_in_ch2_out	,0},
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6020, 0x11, &an_in_ch3_out	,0},
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6030, 0x11, &an_in_ch4_out	,0},
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6040, 0x11, &an_in_ch5_out	,0},
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6050, 0x11, &an_in_ch6_out	,0},
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6060, 0x11, &an_in_ch7_out	,0},
	{0, 4, VENDOR_ID, 0x0bc03052, 0x6070, 0x11, &an_in_ch8_out	,0},
	/*Analog EL3008 in Input*/ 
	/*lvdt out*/
	{0, 5, VENDOR_ID, 0x13d03052, 0x6001, 0x01, &lvdt_pos		,0},
	{0, 5, VENDOR_ID, 0x13d03052, 0x6000, 0x01, &set_position_done	,0},
	{0, 5, VENDOR_ID, 0x13d03052, 0x7000, 0x01, &lvdt_send		,0},
	{0, 5, VENDOR_ID, 0x13d03052, 0x7000, 0x11, &lvdt_set		,0},
	/*Load_Cell*/
	//{0, 6, VENDOR_ID, 0x13d03052, 0x7000, 0x11, &lvdt_set		,0},
	/*Displacement*/
	{}
};

/********************************** CONFIGURATION END********************************/
void check_domain1_state(void)
{
	ec_domain_state_t ds;

	ecrt_domain_state(domain1, &ds);

	if (ds.working_counter != domain1_state.working_counter) {
		printf("Domain1: WC %u.\n", ds.working_counter);
	}
	if (ds.wc_state != domain1_state.wc_state) {
		printf("Domain1: State %u.\n", ds.wc_state);
	}
	domain1_state = ds;
}

/*****************************************************************************/

void check_master_state(void)
{
	ec_master_state_t ms;

	ecrt_master_state(master, &ms);

	if (ms.slaves_responding != master_state.slaves_responding) {
		printf("%u slave(s).\n", ms.slaves_responding);
	}
	if (ms.al_states != master_state.al_states) {
		printf("AL states: 0x%02X.\n", ms.al_states);
	}
	if (ms.link_up != master_state.link_up) {
		printf("Link is %s.\n", ms.link_up ? "up" : "down");
	}

	master_state = ms;
}

/*****************************************************************************/

void check_slave_config_states(void)
{
	ec_slave_config_state_t s;

	ecrt_slave_config_state(sc, &s);

	if (s.al_state != sc_ana_in_state.al_state) {
		printf("AnaIn: State 0x%02X.\n", s.al_state);
	}
	if (s.online != sc_ana_in_state.online) {
		printf("AnaIn: %s.\n", s.online ? "online" : "offline");
	}
	if (s.operational != sc_ana_in_state.operational) {
		printf("AnaIn: %soperational.\n", s.operational ? "" : "Not ");
	}

	sc_ana_in_state = s;
}


static bool initialized = false;
static double current_ema = 0;

// Function to compute the Exponential Moving Average (EMA)
static double Dist_EMAmovingAverage(double value,double alpha) {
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


float getLVDTpos(){
	LVDT_VAL = ((EC_READ_S32(domain1_pd + lvdt_pos)) - LVDT_HOMING_POS);
	return Dist_EMAmovingAverage(LVDT_VAL*LVDT_RESOLUTION,0.005);
}


void LVDT_Zero_Set()
{
	LVDT_HOMING_POS = EC_READ_S32(domain1_pd + lvdt_pos);
	std::ofstream outfile(filename);
	if (outfile.is_open()) {
		outfile << LVDT_HOMING_POS;
		outfile.close();
		std::cout << "Wrote number: " << LVDT_HOMING_POS << " to " << filename << std::endl;
	} else {
		std::cerr << "Error: Cannot open file for writing.\n";
	}
}



int init_ethercat()
{
	Motor		=	OFF_M;
	Pressure	=	OFF_M;
	Encoder		=	OFF_M;
	LVDT		=	OFF_M;
	Load_Cell	=	OFF_M;
	Actuator	=	OFF_M;
	Oil_Filter	=	OFF_M;
	Oil_Level	=	OFF_M;
	Oil_Temperature	=	OFF_M;
	Oil_Current	=	OFF_M;
	Error_SW	=	OFF_M;
	LIMITER_IP	=	OFF_M;
	std::ifstream infile(filename);
	if (infile.is_open()) {
		infile >> LVDT_HOMING_POS;
		infile.close();
		std::cout << "Read number: " << LVDT_HOMING_POS << " from " << filename << std::endl;
	} else {
		std::cerr << "Error: Cannot open file for reading.\n";
	}

	master = ecrt_request_master(0);
	if (!master) {
		fprintf(stderr, "Failed to request master!\n");
		return -1;
	}

	domain1 = ecrt_master_create_domain(master);
	if (!domain1) {
		fprintf(stderr, "Failed to create domain!\n");
		return -1;
	}

	sc = ecrt_master_slave_config(master, 0, 0, VENDOR_ID, 0x044c2c52);
	if (!sc) {
		fprintf(stderr, "Failed to get slave config for Ek1100!\n");
		return -1;
	}
	sc = ecrt_master_slave_config(master, 0, 1, VENDOR_ID, 0x05813052);
	if (!sc) {
		fprintf(stderr, "Failed to get slave config for EL1409!\n");
		return -1;
	}
	sc = ecrt_master_slave_config(master, 0, 2, VENDOR_ID, 0x13ed3052);
	if (!sc) {
		fprintf(stderr, "Failed to get slave config for EL5101!\n");
		return -1;
	}
	sc = ecrt_master_slave_config(master, 0, 3, VENDOR_ID, 0x07d83052);
	if (!sc) {
		fprintf(stderr, "Failed to get slave config for EL2008!\n");
		return -1;
	}
	sc = ecrt_master_slave_config(master, 0, 4, VENDOR_ID, 0x0bc03052);
	if (!sc) {
		fprintf(stderr, "Failed to get slave config for EL3008!\n");
		return -1;
	}
	sc = ecrt_master_slave_config(master, 0, 5, VENDOR_ID, 0x13d03052);
	if (!sc) {
		fprintf(stderr, "Failed to get slave config for EL5072!\n");
		return -1;
	}


	// Register PDO entries to domain
	if (ecrt_domain_reg_pdo_entry_list(domain1, domain_regs)) {
		fprintf(stderr, "Domain PDO entry registration failed!\n");
		return -1;
	}

	if (ecrt_master_activate(master)) {
		fprintf(stderr, "Failed to activate master!\n");
		return -1;
	}

	domain1_pd = ecrt_domain_data(domain1);
	if (!domain1_pd) {
		fprintf(stderr, "Failed to get domain data pointer!\n");
		return -1;
	}

	printf("Starting EtherCAT communication...\n");
	return 1;
}

int16_t digi_out = 0;

void IDLE_Ethercat_Check()
{
	Digi_Input.dgi = EC_READ_U16(domain1_pd + ch1_inp);
	JOG_VALUE = EC_READ_U32(domain1_pd + encoder_values);
	if(Digi_Input.dg.MOTOR_ON_SW && STATE == IDLE_STATE)
	{

		Motor		=	ON_M;
		digi_out = digi_out|1;

	}
	if(Digi_Input.dg.Pressure_up_SW && Motor == ON_M && STATE == IDLE_STATE)
	{
		Pressure	=	ON_M;
		digi_out = digi_out|2;
		Encoder		=	ON_M;
		LVDT		=	ON_M;
		Load_Cell	=	ON_M;
		Actuator	=	ON_M;
		Oil_Filter	=	OFF_M;
		Oil_Level	=	OFF_M;
		Oil_Temperature	=	OFF_M;
		Oil_Current	=	OFF_M;
	}
	if(Digi_Input.dg.RESET_SW && STATE == EMR_STATE)
	{
		STATE = IDLE_STATE;
		digi_out = (digi_out&(~252));
		LIMITER_IP	=	OFF_M;
		Oil_Filter	=	OFF_M;
		Oil_Level	=	OFF_M;
		Oil_Temperature	=	OFF_M;
		Oil_Current	=	OFF_M;
		Error_SW	=	OFF_M;
	}
	if(Digi_Input.dg.Emr_SW)
	{
		Motor		=	OFF_M;
		Pressure	=	OFF_M;
		STATE = EMR_STATE;
		digi_out = (digi_out&(~3));
		digi_out = digi_out|4;
		digi_out = digi_out|8;
	}
	if(Digi_Input.dg.Plant_SW)
	{
	//	RUNNING_MODE=LVDT_MODE;
	}else{
	//	RUNNING_MODE=PLANT_MODEL;
	}
	EC_WRITE_U8(domain1_pd + ch5_out,digi_out);

}
bool sending = false;

void emr_checking_ethercat()
{
	Digi_Input.dgi = EC_READ_U16(domain1_pd + ch1_inp);
//	std::cout<<"Filter_SW"<<Digi_Input.dgi<<"\n";
//	std::cout<<"Digi Input state "<<Digi_Input.dgi<<"\n";
	printf("MOTOR_ON_SW=%u, Pressure_up_SW=%u, RESET_SW=%u, Emr_SW=%u, "
       "Filter_SW=%u, Oil_Level_SW=%u, Error_In_SW=%u, Over_Current_SW=%u, Plant_SW=%u\n",
       Digi_Input.dg.MOTOR_ON_SW,
       Digi_Input.dg.Pressure_up_SW,
       Digi_Input.dg.RESET_SW,
       Digi_Input.dg.Emr_SW,
       Digi_Input.dg.Filter_SW,
       Digi_Input.dg.Oil_Level_SW,
       Digi_Input.dg.Error_In_SW,
       Digi_Input.dg.Over_Current_SW,
       Digi_Input.dg.Plant_SW);
	printf("hex Value	: 0x%04X\n", Digi_Input.dgi);
	printf("digial Value 	::%d\n",EC_READ_U16(domain1_pd + ch1_inp));


	if(Digi_Input.dg.Emr_SW )
	{

		std::cout<<"EMR SET\n";
		std::cout<<"Bool is ::"<<SET_EMR<<"\n";
		SET_EMR = false;
		Motor		=	OFF_M;
		Pressure	=	OFF_M;
		STATE = EMR_STATE;
		digi_out = (digi_out&(~3));
		digi_out = digi_out|4;
		digi_out = digi_out|8;

	}

	if(Digi_Input.dg.RESET_SW && STATE == EMR_STATE)
	{
		STATE = IDLE_STATE;
		digi_out = (digi_out&(~252));

		Oil_Filter	=	OFF_M;
		Oil_Level	=	OFF_M;
		Oil_Temperature	=	OFF_M;
		Oil_Current	=	OFF_M;
		Error_SW	=	OFF_M;
	}
	if(Digi_Input.dg.Filter_SW)
	{
#if 0
		std::cout<<"Filter_SW"<<Digi_Input.dg.Filter_SW<<"\n";
		std::cout<<"LEVEL SET\n";
		Motor		=	OFF_M;
		Pressure	=	OFF_M;
		Oil_Level 	=	ON_M;
		STATE = EMR_STATE;
		std::cout<<"EMR ::"<<STATE<<"\n";
		digi_out = (digi_out&(~3));
		digi_out = digi_out|16;
		digi_out = digi_out|4;
		digi_out = digi_out|8;
#endif
	}
	if(Digi_Input.dg.Oil_Level_SW)
	{
#if 0
		std::cout<<"CURRENT SET\n";
		Oil_Current	=	ON_M;
		Motor		=	OFF_M;
		Pressure	=	OFF_M;
		STATE = EMR_STATE;
		digi_out = (digi_out&(~3));
		digi_out = digi_out|32;
		digi_out = digi_out|4;
		digi_out = digi_out|8;
#endif
	}
	if(Digi_Input.dg.Error_In_SW)
	{
#if 0
		std::cout<<"ERROR SET\n";
		Motor		=	OFF_M;
		Pressure	=	OFF_M;
		Error_SW	=	ON_M;
		STATE = EMR_STATE;
		digi_out = (digi_out&(~3));
		digi_out = digi_out|64;
		digi_out = digi_out|4;
		digi_out = digi_out|8;
#endif
	}
	if(Digi_Input.dg.Over_Current_SW)
	{
#if 0
		std::cout<<"FILTER SET\n";
		Oil_Filter	=	ON_M;
		Motor		=	OFF_M;
		Pressure	=	OFF_M;
		STATE = EMR_STATE;
		digi_out = (digi_out&(~3));
		digi_out = digi_out|128;
		digi_out = digi_out|4;
		digi_out = digi_out|8;
#endif
	}
	EC_WRITE_U8(domain1_pd + ch5_out,digi_out);
}


void StopMach()
{
	recv_domain();
	send_domain();
}

void recv_domain()
{
	ecrt_master_receive(master);
	ecrt_domain_process(domain1);
}

void send_domain()
{
	ecrt_domain_queue(domain1);
	ecrt_master_send(master);
}

/*Send the Actuator position data*/
void SendPosition(int16_t angle)
{
	A1_Temp = angle;
	//std::cout<<"Recived Angle is ::"<<angle<<"Converted voltage is ::"<<volt<<"\n";
}


void update_value()
{
	A0_Temp = EC_READ_S16(domain1_pd + an_in_ch1_out);
	//A1_Temp = EC_READ_S16(domain1_pd + an_in_ch2_out);
	//A2_Temp = EC_READ_S16(domain1_pd + an_in_ch3_out);
	//A3_Temp = EC_READ_S16(domain1_pd + an_in_ch4_out);
	//A4_Temp = EC_READ_S16(domain1_pd + an_in_ch5_out);
	//std::cout<<A0_Temp<<"\n";
	//std::cout<<A1_Temp<<"\n";
	//std::cout<<A2_Temp<<"\n";
	//std::cout<<A3_Temp<<"\n";
}


/*Sends the Plant Load Cell Value via the BNC terminal*/
void SendLoad()
{
	EC_WRITE_S16(domain1_pd + ecat_02_1,a3_Temp);
	EC_WRITE_S16(domain1_pd + ecat_02_2,a3_Temp);
}

/*Sends the Plant LVDT Value via the BNC terminal*/
void SendLVDT()
{
	EC_WRITE_S16(domain1_pd + ecat_03_1,a4_Temp);
	EC_WRITE_S16(domain1_pd + ecat_03_2,a4_Temp);
}

/*Sends the Plant Load Cell Value via the BNC terminal*/
void SendPlantLoad()
{
	//std::cout<<"Send load Value of ::"<<((float)a3_Temp/32767)*10<<"Resolution Values is ::"<<a3_Temp<<"\n";
	EC_WRITE_S16(domain1_pd + ecat_04_1,a3_Temp);
	EC_WRITE_S16(domain1_pd + ecat_04_2,a3_Temp);
}

void UpdatePlantLoad(float load_val)
{
	A2_Temp = load_val;
	a3_Temp = load_val;
}

/*Sends the Plant LVDT Value via the BNC terminal*/
void SendPlantLVDT()
{
	//std::cout<<"Send lvdt Value of ::"<<a4_Temp<<"\n";
	EC_WRITE_S16(domain1_pd + ecat_05_1,a4_Temp);
	EC_WRITE_S16(domain1_pd + ecat_05_2,a4_Temp);
}

void UpdatePlantLVDT(float displacement_val)
{
	A3_Temp =  displacement_val;
	a4_Temp = displacement_val;
}

void check_states()
{
	check_domain1_state();
	check_master_state();
	check_slave_config_states();
}


int16_t gettemperature()
{
	return A0_Temp;
}

int16_t getPlantActuator()
{
	return A1_Temp;
}

/*get the Plant Load Cell Value*/
int getPlantLoad()
{
	return A2_Temp;
}

/*get the Plant LVDT Value*/
int getPlantLVDT()
{
	return A3_Temp;
}

int getLoad()
{
	return getPlantLoad();
}

/*get the Plant LVDT Value*/
int getLVDT()
{
	return getPlantLVDT();
}

void Ethercat_Run()
{
	if(!sending)
	{
		ecrt_master_receive(master);
		ecrt_domain_process(domain1);
		if(STATE == IDLE_STATE || STATE == LOCK_STATE || STATE == EMR_STATE)
		{
			IDLE_Ethercat_Check();
		}
		if(STATE == STOP_STATE)
		{
			if(!PRESSURE)
			{
				Digi_Input.dgi = EC_READ_U16(domain1_pd + ch1_inp);
				JOG_VALUE = EC_READ_U32(domain1_pd + encoder_values);
				digi_out = digi_out&(253);
				EC_WRITE_U8(domain1_pd + ch5_out,digi_out);
				Pressure = OFF_M;
			}
		}
		ecrt_domain_queue(domain1);
		ecrt_master_send(master);
	}
}
