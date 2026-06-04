#include "../global.h"
#include "EthercatManager.h"
#include <fstream>
/****************************************************************************/

/*
//Gain cal from Hydraulic system:
#define RAW_ZERO_COUNT   (-1489580.0)
#define RAW_TO_MM_GAIN   (4.80e-6)
*/

/*
#define RAW_ZERO_COUNT   (-1487903.53)
#define RAW_TO_MM_GAIN   (-5.0799e-6)
*/

// Gain which currently worked on Hyd. sys
#define RAW_ZERO_COUNT   (-320810.5)
#define RAW_TO_MM_GAIN   (4.680e-6)
#define RAW_TO_MM_OFFSET (0.0)
#define LVDT_SCALE   0.0000051285
#define LVDT_OFFSET  6.181779
#define LVDT_OFFSET  0

#define MM_RAW_RESOLUTION 201184.84914399
//Raw=-1,14,71,160
//-251617
/**************************** LOADCELL *************************************/
//#define LOAD_CELL_ZERO_OFFSET 165
//#define LOAD_CELL_N_PER_COUNT 0.00909f

//#define LOAD_CELL_ZERO_OFFSET 118
// #define LOAD_CELL_N_PER_COUNT 0.008844996659f// For ser
#define LOAD_CELL_N_PER_COUNT 2.3529f 
/***************************************************************************/

#define RESOLUTION	3250

double FREQUENCY_HZ = 1;
double AMPLITUDE_V  = 5.0;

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

static int16_t HomingAO = 0;
int     LOAD_CELL_ZERO_OFFSET = 118;

byte_to_bit_t byte_to_bit,byte_to_bit_op;

// EtherCAT
static ec_master_t *master = NULL;
static ec_master_state_t master_state = {};

static ec_domain_t *domain1 = NULL;
static ec_domain_state_t domain1_state = {};

bool ethercat_running = false;                                                                           
bool ethercat_need_restart = false;                                                                      

bool SOLENOID_OFF_SIG = false;
uint16_t digi_out = 0;   // EL2008 (pos 5) - panel/Motor/Pressure outputs
uint16_t di_out  = 0;    // EL2008 (pos 8) - servo driver outputs (SON, EM1, RES, ST1, LSP/LSN)

static ec_slave_config_t *sc = NULL;
static ec_slave_config_state_t sc_ana_in_state = {};

/****************************************************************************/

int LVDT_HOMING_POS = -163975;

// process data
static uint8_t *domain1_pd = NULL;

#define VENDOR_ID       	0x00000002  // Beckhoff
#define PRODUCT_CODE_01    	0x03ec3052  //EL1004 
#define PRODUCT_CODE_02    	0x07d43052  //EL2004

#define SCALE_N_PER_COUNT  (9.80665f / 1100.0f)

std::string filename = "/opt/yata_neri/Cycles/lvdt_zero.txt";

static uint8_t last_button_state = 0;
static uint8_t led_state = 0; // Motor ON/OFF toggle

static uint8_t Last_P_SW_state = 0;
static uint8_t P_SW_state = 0; //  Pressure Up toggle
static uint8_t Last_Sol_Motor_state = 0;  //  toggle change variable for pin 13 sol motor
static uint8_t Sol_Motor_state = 0;
static uint8_t Last_Sol_Press_state = 0;  // toggle change variable for pin 14 sol pressure 
static uint8_t Sol_Press_state = 0;

static volatile bool run = true;

/****************************************************************************/
static unsigned int ch1_inp          = 0;  // EL1409 Digital Input
static unsigned int encoder_ctrl     = 0;
static unsigned int encoder_value    = 0;
static unsigned int encoder_status   = 0;
static unsigned int encoder_values   = 0;
static unsigned int encoder_latch    = 0;

static unsigned int a_out_ch1        = 0;  // EL4134 Analog Output Ch1
/*
   static unsigned int an_in_ch1_out    = 0;  // EL3008 Analog Inputs
   static unsigned int an_in_ch2_out    = 0;
   static unsigned int an_in_ch3_out    = 0;
   static unsigned int an_in_ch4_out    = 0;
   static unsigned int an_in_ch5_out    = 0;
   static unsigned int an_in_ch6_out    = 0;
   static unsigned int an_in_ch7_out    = 0;
   static unsigned int an_in_ch8_out    = 0;
   */
static unsigned int ch5_out          = 0;  // EL2008 Digital Output (pos 5)
static unsigned int Servo_pin        = 0;   // PDO offset for EL2008 (2nd module)

static unsigned int lvdt_pos         = 0;  // EL5072 LVDT Channel 1
static unsigned int lvdt_pos_ch2     = 0;  // EL5072 LVDT Channel 2
static unsigned int lvdt_send        = 0;
static unsigned int lvdt_set         = 0;

static unsigned int load_cell_val    = 0;  // EL3356 Load Cell Value
static unsigned int load_cell_float_val  = 0;  // EL3356 Load Cell Value
static unsigned int load_cell_status = 0;
static int32_t 	    LC_Raw           = 0;
static uint16_t     LC_Status        = 0;

static unsigned int ecat_02_1        = 0;
static unsigned int ecat_02_2        = 0;
static unsigned int ecat_03_1        = 0;
static unsigned int ecat_03_2        = 0;
static unsigned int ecat_04_1        = 0;
static unsigned int ecat_04_2        = 0;
static unsigned int ecat_05_1        = 0;
static unsigned int ecat_05_2        = 0;

static unsigned int ao1 = 0,ao2 = 0,ao3 = 0,ao4 = 0;//EL4134
static unsigned int ai1 = 0,ai2 = 0,ai3 = 0,ai4 = 0;//EL3008
static float last_lvdt_val = 0.0f; // for the Alarm code send to the gui
static int   last_load_raw = 0;
/************** LVDT Connection check *************/
/******** LVDT SDO MONITOR ********/
static ec_sdo_request_t *lvdt_current_req = NULL;
static float lvdt_current_mA = 0.0f;
static uint32_t lvdt_cycle_counter = 0;
/* Print state tracking */
static bool last_lvdt_state = false;
#define LVDT_SDO_CHECK_INTERVAL 200   // 200 ms (loop = 1 ms)
#define LC_SDO_CHECK_INTERVAL 200
/*************** EL3356 PDO CONFIG ****************/

static ec_pdo_entry_info_t el3356_pdo_entries[] = {
	{0x6000, 0x01, 16},   // Status word
	{0x6000, 0x11, 32},   // Measured value (signed int)
	{0x6000, 0x12, 32},   // FLOAT value
};

static ec_pdo_info_t el3356_pdos[] = {
	{0x1a00, 1, &el3356_pdo_entries[0]}, // Status PDO
	{0x1a01, 1, &el3356_pdo_entries[1]}, // INT Value PDO
	{0x1a02, 1, &el3356_pdo_entries[2]}, // FLOAT PDO

};

/* -------- Load Cell Monitoring -------- */

static ec_sdo_request_t *lc_ext_ref_req = NULL;

static bool loadcell_ext_ref_fault = false;
static uint32_t lc_cycle_counter = 0;
#define LC_SDO_CHECK_INTERVAL 500   // 500 ms (thread = 1 ms)
static bool last_lc_state = false;

static ec_sync_info_t el3356_syncs[] = {
	{0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE}, 		// SM0 Mailbox OUT
	{1, EC_DIR_INPUT,  0, NULL, EC_WD_DISABLE}, 		// SM1 Mailbox IN
	{2, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE}, 		// SM2 RxPDO (unused)
	{3, EC_DIR_INPUT,  3, el3356_pdos, EC_WD_DISABLE}, 	// SM3 TxPDO
	{0xff}
};  // EL3356 Sync manager

/********************************** PDO CONFIG *****************************************/

const ec_pdo_entry_reg_t domain_regs[] = {

	/*************** SLAVE 1 — EL1409 — Digital Inputs ***************/
	{0, 1, 0x00000002, 0x05813052, 0x6000, 0x01, &ch1_inp, 0},

	/*************** SLAVE 2 — EL5101 — Incremental Encoder ***************/
	{0, 2, 0x00000002, 0x13ed3052, 0x6000, 0x01, &encoder_status, 0},
	{0, 2, 0x00000002, 0x13ed3052, 0x6000, 0x02, &encoder_values, 0},
	{0, 2, 0x00000002, 0x13ed3052, 0x6000, 0x03, &encoder_latch, 0},

	{0, 2, 0x00000002, 0x13ed3052, 0x7000, 0x01, &encoder_ctrl, 0},
	{0, 2, 0x00000002, 0x13ed3052, 0x7000, 0x02, &encoder_value, 0},

	/*************** SLAVE 3 — EL4134 — Analog Output (4-CH) ***************/
	/*{0, 3, 0x00000002, 0x10263052, 0x7000, 0x01, &a_out_ch1, 0},
	  {0, 3, 0x00000002, 0x10263052, 0x7010, 0x01, &ecat_02_1, 0},
	  {0, 3, 0x00000002, 0x10263052, 0x7020, 0x01, &ecat_02_2, 0},
	  {0, 3, 0x00000002, 0x10263052, 0x7030, 0x01, &ecat_03_1, 0},*/

	{0, 3, 0x00000002, 0x10263052, 0x7000, 0x01, &ao1, 0},  // Ch1
	{0, 3, 0x00000002, 0x10263052, 0x7010, 0x01, &ao2, 0},  // Ch2
	{0, 3, 0x00000002, 0x10263052, 0x7020, 0x01, &ao3, 0},  // Ch3
	{0, 3, 0x00000002, 0x10263052, 0x7030, 0x01, &ao4, 0},  // Ch4

	/*************** SLAVE 4 — EL3008 — Analog Inputs (8-CH) ***************/
	/* {0, 4, 0x00000002, 0x0bc03052, 0x6000, 0x11, &an_in_ch1_out, 0},
	   {0, 4, 0x00000002, 0x0bc03052, 0x6010, 0x11, &an_in_ch2_out, 0},
	   {0, 4, 0x00000002, 0x0bc03052, 0x6020, 0x11, &an_in_ch3_out, 0},
	   {0, 4, 0x00000002, 0x0bc03052, 0x6030, 0x11, &an_in_ch4_out, 0},
	   {0, 4, 0x00000002, 0x0bc03052, 0x6040, 0x11, &an_in_ch5_out, 0},
	   {0, 4, 0x00000002, 0x0bc03052, 0x6050, 0x11, &an_in_ch6_out, 0},
	   {0, 4, 0x00000002, 0x0bc03052, 0x6060, 0x11, &an_in_ch7_out, 0},
	   {0, 4, 0x00000002, 0x0bc03052, 0x6070, 0x11, &an_in_ch8_out, 0},*/

	{0, 4, 0x00000002, 0x0bc03052, 0x6000, 0x11, &ai1, 0},
	{0, 4, 0x00000002, 0x0bc03052, 0x6010, 0x11, &ai2, 0},
	{0, 4, 0x00000002, 0x0bc03052, 0x6020, 0x11, &ai3, 0},
	{0, 4, 0x00000002, 0x0bc03052, 0x6030, 0x11, &ai4, 0},

	/*************** SLAVE 5 — EL2008 — Digital Output ***************/
	{0, 5, 0x00000002, 0x07d83052, 0x7000, 0x01, &ch5_out, 0},

	/*************** SLAVE 6 — EL5072 — LVDT / Inductive Sensor ***************/
	/* TxPDO (Position + Status) */
	{0, 7, 0x00000002, 0x13d03052, 0x6001, 0x01, &lvdt_pos, 0},
	{0, 7, 0x00000002, 0x13d03052, 0x6011, 0x01, &lvdt_pos_ch2, 0},

	/* RxPDO (Set Position) */
	{0, 7, 0x00000002, 0x13d03052, 0x7000, 0x01, &lvdt_send, 0},
	{0, 7, 0x00000002, 0x13d03052, 0x7000, 0x11, &lvdt_set, 0},

	/******************* SLAVE 7 EL6001 *******************/
	/*
	   {0, 7, 0x00000002, 0x17713052, 0x1600, 0x01, &rs422_rx_request, 0},  // Receive request flag
	   {0, 7, 0x00000002, 0x17713052, 0x1600, 0x02, &rs422_rx_length,  0},  // Received length
	   {0, 7, 0x00000002, 0x17713052, 0x1600, 0x03, &rs422_rx_byte0,   0},  // First received byte
	   {0, 7, 0x00000002, 0x17713052, 0x1600, 0x04, &rs422_rx_byte1,   0},  // Second
	   {0, 7, 0x00000002, 0x17713052, 0x1600, 0x05, &rs422_rx_byte2,   0},  // Third
	   */
	/*************** SLAVE 8 — EL2008 — Digital Output #2 ***************/
	{0, 6, 0x00000002, 0x07d83052, 0x7000, 0x01, &Servo_pin, 0},

	/*************** SLAVE 10 — EL3356 — Load Cell ***************/
	{0, 9, 0x00000002, 0x0d1c3052, 0x6000, 0x11, &load_cell_val, 0},
	{0, 9, 0x00000002, 0x0d1c3052, 0x6000, 0x01, &load_cell_status, 0},
	{0, 9, 0x00000002, 0x0d1c3052, 0x6000, 0x12, &load_cell_float_val, 0},
	{}
};

/*************************** The END **************************************/
bool ethercat_slaves_check()
{
	ec_master_state_t ms{};
	ecrt_master_state(master, &ms);

	printf("Detected %d EtherCAT slaves\n", ms.slaves_responding);

	if (ms.slaves_responding != 10) {
		printf("EC002 → Slave count mismatch! (expected 11)\n");
		Alarm_code = EC002;
		ProcessAlarm();
	}

	auto check = [&](int pos, uint32_t prod, Beckhoff_t& status, const char* name)
	{
		ec_slave_config_t* sc_local =
			ecrt_master_slave_config(master, 0, pos, 0x00000002, prod);

		if (!sc_local) {
			printf("Slave %d (%s) CONFIG FAILED\n", pos, name);
			status = FAILED;
		}
		ec_slave_config_state_t st{};
		ecrt_slave_config_state(sc_local, &st);

		if (!st.online) {
			printf("Slave %d (%s) OFFLINE\n", pos, name);
			status = FAILED;
		}
		printf("Slave %d (%s) OK\n", pos, name);
		status = OK;
		return true;
	};
	bool ok = true;
	ok &= check(0, 0x044c2c52, EK1100_Status,  "EK1100");
	ok &= check(1, 0x05813052, EL1409_Status,  "EL1409");
	ok &= check(2, 0x13ed3052, EL5101_Status,  "EL5101");
	ok &= check(3, 0x10263052, EL4134_Status,  "EL4134");
	ok &= check(4, 0x0bc03052, EL3008_Status,  "EL3008");
	ok &= check(5, 0x07d83052, EL2008_1_Status, "EL2008 (1)");
	ok &= check(7, 0x13d03052, EL5072_Status,  "EL5072");
	//ok &= check(7, 0x17713052, EL6001_Status,  "EL6001");
	ok &= check(6, 0x07d83052, EL2008_2_Status, "EL2008 (2)");
	ok &= check(8, 0x25283052, EL9512_Status,  "EL9512");
	ok &= check(9, 0x0d1c3052, EL3356_Status, "EL3356");
	if (!ok) {
		printf("EC002: Topology check FAILED\n");
		Alarm_code = EC002;
		ProcessAlarm();
	}

	printf("EtherCAT topology OK\n");
	return true;
}
/*******************************************************************************/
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
	// ===== PDO TIMEOUT → EC003 =====
	static uint32_t last_wc = 0;
	static int same_wc_count = 0;

	if (ds.working_counter == last_wc) {
		same_wc_count++;
	} else {
		same_wc_count = 0;
	}

	if (same_wc_count > 10 && Alarm_code != EC003) {
		printf("EC003: PDO working counter not changing (Timeout)\n");
		Alarm_code = EC003;
		ProcessAlarm();
	}

	last_wc = ds.working_counter;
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


	// ETHERCAT FAULT → EC001
	if (!ms.link_up && Alarm_code != EC001) {
		Alarm_code = EC001;
		ProcessAlarm();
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

/************/
// Fo Analog_OUTPUT :
int16_t V_to_raw(double v) {
	if (v > 10.0) v = 10.0;
	if (v < -10.0) v = -10.0;
	return (int16_t)(v * 3276.7);
}

double raw_to_V(int16_t r) {
	return r / 3276.7;
}

/************/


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
bool Lvdt_Check()
{
    ec_request_state_t state = ecrt_sdo_request_state(lvdt_current_req);
    /* Read completed SDO */
    if (state == EC_REQUEST_SUCCESS)
    {
        lvdt_current_mA = *((float*) ecrt_sdo_request_data(lvdt_current_req));
    }
    // Request new SDO read every 200ms 
    if ((lvdt_cycle_counter % LVDT_SDO_CHECK_INTERVAL == 0) &&
        (state != EC_REQUEST_BUSY))
    {
        ecrt_sdo_request_read(lvdt_current_req);
    }
    lvdt_cycle_counter++;
   // Connection logic 
    return (lvdt_current_mA > 1.0f);
}

float getLVDTpos(){

	LVDT_VAL = ((EC_READ_S32(domain1_pd + lvdt_pos)) - LVDT_HOMING_POS);
	//printf(" Raw=%d Actual=%.1f\n",(EC_READ_S32(domain1_pd + lvdt_pos)),((LVDT_VAL*LVDT_SCALE) * (-1)));
	return (LVDT_VAL*LVDT_SCALE) * (1) ;

	//return (EC_READ_S32(domain1_pd + lvdt_pos) * LVDT_SCALE) + LVDT_OFFSET;
}
void Lvdt_to_Bnc()
{
    float lvdt_mm = getLVDTpos();   // Read LVDT in mm
    float voltage = lvdt_mm * 0.2f; // scale plus or minus 50mm converts to plus/minus 10V ( 1mm = 0.2V)
    if (voltage > 10.0f)  voltage = 10.0f;
    if (voltage < -10.0f) voltage = -10.0f;
    int16_t raw = V_to_raw(voltage);// Convert voltage → raw DAC value
    EC_WRITE_S16(domain1_pd + ao2, raw);// Send to EL4134 Channel 2
    // printf("LVDT=%.2f mm | V=%.2f V | RAW=%d\n", lvdt_mm, voltage, raw);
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

void LOADCELL_Zero_set(){
	if (LC_ZERO){
		std::cout<<"\tLC_Zero_set\n";
		LOAD_CELL_ZERO_OFFSET = EC_READ_S32(domain1_pd + load_cell_val);
		LC_ZERO = false;
	}

}

int init_ethercat()
{
	Motor		=	OFF_M;
	Pressure	=	OFF_M;
	Encoder		=	OFF_M;
	//LVDT		=	OFF_M;
	//Load_Cell	=	OFF_M;
	Actuator	=	OFF_M;
	Oil_Filter	=	OFF_M;
	Oil_Level	=	OFF_M;
	Oil_Temperature	=	OFF_M;
	Oil_Current	=	OFF_M;
	Error_SW	=	OFF_M;
	//LIMITER_IP	=	OFF_M;

	std::ifstream infile(filename);
	if (infile.is_open()) {
		infile >> LVDT_HOMING_POS;
		infile.close();
		std::cout << "Read number: " << LVDT_HOMING_POS << " from " << filename << std::endl;
	} else {
		std::cerr << "Error: Cannot open file for reading.\n";
	}

	// Request master
	master = ecrt_request_master(0);
	if (!master) {
		fprintf(stderr, "Failed to request master!\n");
		Alarm_code = EC001;
		ProcessAlarm();
		//return -1;
	}else{
		printf("Master done\n");
	}

	// domain creation
	domain1 = ecrt_master_create_domain(master);
	if (!domain1) {
		fprintf(stderr, "Failed to create domain!\n");
		Alarm_code = EC001;
		ProcessAlarm();
		//return -1;
	}else{
		printf("Domain done\n");
	}

	if (ethercat_slaves_check() <= 0) {
		printf("Slave order mismatch or slave missing!\n");
		Alarm_code = EC002;
		ProcessAlarm();
		//return -1;
	}
	/******************EL3356 SDO Configs**************/
	ec_slave_config_t *sc_lc;
	sc_lc = ecrt_master_slave_config( master,0,9, 0x00000002, 0x0d1c3052); 
	if (!sc_lc) {
		printf("EL3356 slave config failed\n");
		return -1;
	}
	if (ecrt_slave_config_pdos(sc_lc, EC_END, el3356_syncs)) {
		printf("EL3356 PDO config failed\n");
		return -1;
	}
	printf("EL3356 PDO configured\n");
	 /******** LOAD CELL SDO CHECK ********/
	lc_ext_ref_req = ecrt_slave_config_create_sdo_request(sc_lc, 0xA000, 0x13, 1);
	if (!lc_ext_ref_req) {
    		printf("Failed to create LoadCell SDO request\n");
    		return -1;
		}
	ecrt_sdo_request_timeout(lc_ext_ref_req, 500);
	printf("EL3356 EXT_REF monitoring enabled\n");
		/******** LVDT SDO MONITORING ********/
	ec_slave_config_t *sc_lvdt;
	sc_lvdt = ecrt_master_slave_config(master, 0, 7, 0x00000002, 0x13d03052);
	if (!sc_lvdt)
		{
    			printf("EL5072 slave config failed\n");
    			return -1;
		}
	lvdt_current_req = ecrt_slave_config_create_sdo_request(sc_lvdt, 0x9000, 0x19, 4);
	if (!lvdt_current_req)
		{
   			 printf("Failed to create LVDT current SDO request\n");
    			 return -1;
		}
	ecrt_sdo_request_timeout(lvdt_current_req, 500);
		/* First read request */
	ecrt_sdo_request_read(lvdt_current_req);
	printf("EL5072 excitation current monitoring enabled\n");
	// Register PDO
	if (ecrt_domain_reg_pdo_entry_list(domain1, domain_regs)) {
		printf("Domain Failed\n");
		fprintf(stderr, "Domain PDO entry registration failed!\n");
		return -1;
	}else{
		printf("Domain done\n");
	}

	// Activate master
	if (ecrt_master_activate(master)) {
		printf("Master Activate Failed\n");
		fprintf(stderr, "Failed to activate master!\n");
		Alarm_code = EC001;
		ProcessAlarm();
		return -1;
	}else{
		printf("master Activate done\n");
	}

	//process data pointer
	domain1_pd = ecrt_domain_data(domain1);
	if (!domain1_pd) {
		printf("Failed to get domain data pointer!\n");
		fprintf(stderr, "Failed to get domain data pointer!\n");
		return -1;
	}else{
		printf("Domain Data done\n");
	}
	printf("Starting EtherCAT communication...\n");
	ethercat_running = true;
	di_out = 0;
	return 1;
}
void IDLE_Ethercat_Check()
{
	EC_WRITE_S16(domain1_pd + ao1, V_to_raw(0));
	Digi_Input.dgi = EC_READ_U16(domain1_pd + ch1_inp);

	uint8_t current_button_state          = Digi_Input.dg.MOTOR_ON_SW;
	uint8_t current_pressure_button_state = Digi_Input.dg.Pressure_up_SW;
	uint8_t current_sol_motor_state       = Digi_Input.dg.Sol_Motor; // Sol valve motor on 13th pin 
	uint8_t current_sol_press_state       = Digi_Input.dg.Sol_Pressure; //sol valve motor on 14th pin 
	bool fault_emr =  Digi_Input.dg.Emr_SW || Digi_Input.dg.Filter_SW || Digi_Input.dg.Oil_Level_SW  || Digi_Input.dg.Error_In_SW || Digi_Input.dg.Over_Current_SW;


	/************** EMR / FAULT HANDLING **************/
	if (STATE == EMR_STATE){
		Motor        = OFF_M;
		Pressure     = OFF_M;
		Encoder      = OFF_M;
		//LVDT         = OFF_M;
		//Load_Cell    = OFF_M;
		Actuator     = OFF_M;
		digi_out = 0;
		digi_out |= 4;   // EMR indicator
		digi_out |= 8;   // RESET indicator
		di_out = 4;
		EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);

		if(Digi_Input.dg.MOTOR_ON_SW || Digi_Input.dg.Pressure_up_SW){
			Alarm_code = EMR001;
			ProcessAlarm();
			std::cout<<"EMR Need restart\n";
		}
		else {
			Alarm_code = NONE;
			ProcessAlarm();
		}
		//printf("STATE = EMR_STATE\n");
	}
	if (fault_emr) {
		//printf("FAULT EMR is Pressed or Other EMR state\n");
		STATE = EMR_STATE;
		// STOP EVERYTHING
		Motor        = OFF_M;
		Pressure     = OFF_M;
		Encoder      = OFF_M;
		//LVDT         = OFF_M;
		//Load_Cell    = OFF_M;
		Actuator     = OFF_M;

		digi_out = 0;
		digi_out |= 4;   // EMR indicator
		digi_out |= 8;   // RESET indicator

		if (Digi_Input.dg.Filter_SW){       
			Oil_Filter  =  ON_M;
			digi_out |= 16;   // bit 4
		}
		if (Digi_Input.dg.Oil_Level_SW){   
			Oil_Level  =  ON_M;
			digi_out |= 32;  // bit 5
		}
		if (Digi_Input.dg.Error_In_SW) {
			Error_SW    = ON_M; 
			digi_out |= 64;   // bit 6
		}
		if (Digi_Input.dg.Over_Current_SW){
			Oil_Current  = ON_M;
			digi_out |= 128;  // bit 7
		}

		led_state         = 0;
		last_button_state = 0;
		P_SW_state        = 0;
		Last_P_SW_state   = 0;

		EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
		di_out = 4;
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);

		if(Digi_Input.dg.MOTOR_ON_SW || Digi_Input.dg.Pressure_up_SW){
			Alarm_code = EMR001;
			ProcessAlarm();
			std::cout<<"EMR Need restart\n";
		}
		else {
			Alarm_code = NONE;
			ProcessAlarm();
		}

		//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		return;
	}

	/************** RESET FROM EMR **************/
	if (Digi_Input.dg.RESET_SW && STATE == EMR_STATE) {

		printf("RST EMR\n");
		STATE = IDLE_STATE;

		digi_out &= ~252;  
		digi_out &= ~3;   

		Motor    = OFF_M;
		Pressure = OFF_M;
		LIMT_COUNTER_DATA = 0;
		//LIMITER_IP      = OFF_M;
		LIMITER         = false;
		Oil_Filter      = OFF_M;
		Oil_Level       = OFF_M;
		Oil_Temperature = OFF_M;
		Oil_Current     = OFF_M;
		Error_SW        = OFF_M;

		led_state         = 0;
		last_button_state = 0;
		P_SW_state        = 0;
		Last_P_SW_state   = 0;

		EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
		di_out = 0;
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
		//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		return;
	}

	/************** MOTOR ON / OFF TOGGLE **************/
	if ((STATE != EMR_STATE) && current_button_state && !last_button_state) {
		led_state = !led_state;
		if (led_state) {
			// Motor ON
			digi_out |= 1;        
			Motor = ON_M;
			di_out |= 64;
			printf("........Motor_ON_Switch_ON_State............\n");
		} else {
			// Motor OFF
			digi_out &= ~1;
			di_out   &= ~64;	
			Motor = OFF_M;
			printf("........Motor_ON_Switch_OFF_State...........\n");
			Pressure = OFF_M;
			P_SW_state = 0;
			digi_out &= ~2;         // clear Pressure bit
			di_out   &= ~128;
			//Encoder = OFF_M;
			//LVDT = OFF_M;
			//Load_Cell = OFF_M;
			Actuator = OFF_M;
			Oil_Filter = OFF_M;
			Oil_Level = OFF_M;
			Oil_Temperature = OFF_M;
			Oil_Current = OFF_M;
			//di_out = 4;
			//EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
		}
		EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
	}
	if(MOTOR_ON_SIG && STATE == IDLE_STATE)
	{
		MOTOR_ON_SIG = false;
		//PRESSURE_ON_SIG = false;
		//MOTOR_OFF_SIG = false;

		digi_out |= 1;        
		Motor = ON_M;
		di_out |= 64;
	        di_out |= 16;	
		printf("........Motor_ON_Switch_ON_State  & Solenoid motor pin ON ............\n");
		Pressure = ON_M;
		digi_out |= 2;     // bit1 = 1
		di_out |= 128;
		di_out |= 32;
		printf("\n........Pressure_UP_Switch__ON_Mode  &  Solenoid Presure pin ON............\n");

		EC_WRITE_S16(domain1_pd + ao3, V_to_raw(10.0));
		Encoder = ON_M;
		//LVDT = ON_M;
		//Load_Cell = ON_M;
		Actuator = ON_M;

		Oil_Filter = OFF_M;
		Oil_Level = OFF_M;
		Oil_Temperature = OFF_M;
		Oil_Current = OFF_M;
		di_out = 192;
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
		EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
	}
	//if(MOTOR_OFF_SIG && (STATE == IDLE_STATE || STATE == EMR_STATE)){
	if(MOTOR_OFF_SIG){

		MOTOR_OFF_SIG = false;
		STATE = IDLE_STATE;
		digi_out = (digi_out & (~252));  // clear bits 2..7
			
		digi_out = 0;
		digi_out &= ~1;        
		di_out 	 &= ~64;
	        di_out   &= ~16;	
		printf("Motor off \n");

		digi_out &= ~2;     // bit1 = 1
		di_out   &= ~128;
		di_out   &= ~32;
		printf("Pressure off \n");

		//printf("\n ....................splenoid 2 & 1 after pressure up and Motor off state..............\n");
		printf("RST || Idle state\n");

		Motor 		= OFF_M;
		Pressure	= OFF_M;
		Oil_Filter     	= OFF_M;
		Oil_Level      	= OFF_M;
		Oil_Temperature	= OFF_M;
		Oil_Current    	= OFF_M;
		Error_SW       	= OFF_M;

		EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
		di_out = 4;
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);

	}
	  if(SOLENOID_OFF_SIG)
		{
                 SOLENOID_OFF_SIG = false;
               printf("SEQUENCE OFF SIGNAL RECEIVED\n");

    /* Solenoid Pressure OFF */
   		 di_out &= ~32;
                  printf("\n Solenoid 2 is off \n");
    /* Solenoid Motor OFF */
   		 di_out &= ~16;
		printf("\n Solenoid 2 is off \n");

    /* Pressure OFF */
    		digi_out &= ~2;
   	         Pressure = OFF_M;
		printf("\n Solenoid 2 is off \n");

    /* Motor OFF */
   		 digi_out &= ~1;
   		 Motor = OFF_M;
		printf("\n Solenoid 2 is off \n");

    /* Servo OFF */
    		di_out &= ~64;
   		 di_out &= ~128;

    EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
    EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
}

	last_button_state = current_button_state;

	/************** PRESSURE UP TOGGLE **************/
	if (current_pressure_button_state && !Last_P_SW_state && Motor == ON_M && STATE == IDLE_STATE)
	{
		P_SW_state = !P_SW_state;
		if (P_SW_state) {
			Pressure = ON_M;
			digi_out |= 2;     // bit1 = 1
			di_out |= 128;
			printf("\n........Pressure_UP_Switch__ON_Mode............\n");
			Encoder = ON_M;
			//LVDT = ON_M;
			//Load_Cell = ON_M;
			Actuator = ON_M;
			EC_WRITE_S16(domain1_pd + ao3, V_to_raw(10.0));
			Oil_Filter = OFF_M;
			Oil_Level = OFF_M;
			Oil_Temperature = OFF_M;
			Oil_Current = OFF_M;
			//di_out = 0;
			//EC_WRITE_U8(domain1_pd + Servo_pin, di_out);

		} else {
			Pressure = OFF_M;
			digi_out &= ~2;   // clear bit1
			di_out &= ~128;
			printf("\n........Pressure_UP_Switch_OFF_Mode............\n");
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
			//Encoder = OFF_M;
			//LVDT = OFF_M;
			//Load_Cell = OFF_M;
			Actuator = OFF_M;
			Oil_Filter = OFF_M;
			Oil_Level = OFF_M;
			Oil_Temperature = OFF_M;
			Oil_Current = OFF_M;
			di_out = 4;
		}
		EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
	}
	Last_P_SW_state = current_pressure_button_state;
	if (current_sol_motor_state && !Last_Sol_Motor_state && STATE != EMR_STATE && Motor == ON_M && Pressure == ON_M)
	{
		Sol_Motor_state = !Sol_Motor_state;  // Vsalve motor camprision
		if (Sol_Motor_state)
		{
			di_out |= 16;     // EL2008 pin5 HIGH
			printf("**********  Solenoid valve Motor ON  ********\n");
		}
		else
		{
			di_out &= ~16;    // EL2008 pin5 LOW
			printf("******** Solenoid valve  Motor OFF **************\n");
		}
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
	}
	Last_Sol_Motor_state = current_sol_motor_state;  // Edge dtetct of the Pin 14 
	if (current_sol_press_state && !Last_Sol_Press_state && STATE != EMR_STATE && Motor == ON_M && Pressure == ON_M) 
	{
		Sol_Press_state = !Sol_Press_state;
		if (Sol_Press_state)
		{
			di_out |= 32;     // EL2008 pin6 HIGH
			printf("******  Solenoid valve  Pressure ON******\n");
		}
		else
		{
			di_out &= ~32;    // EL2008 pin6 LOW
			printf("****** Solenoid valve Pressure OFF*******\n");
		}
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
	}
	Last_Sol_Press_state = current_sol_press_state;
	if (STATE == STOP_STATE) {
		if (!PRESSURE) {
			Digi_Input.dgi = EC_READ_U16(domain1_pd + ch1_inp);
			JOG_VALUE = EC_READ_U32(domain1_pd + encoder_values);
			//digi_out = digi_out & (253);  // clear bit1 (Pressure)
			EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
			//Pressure = OFF_M;
			//di_out = 4;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
		}
	}
	EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
	/*if (Motor == ON_M && Pressure == ON_M && (STATE == IDLE_STATE || STATE == LEARNING_STATE || STATE == RUNNING_STATE))
	  {
	  di_out = 0 + 192;
	  EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
	  }
	  else {
	  di_out = 4 + 0;
	  EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
	  }*/
}
bool sending = false;
void emr_checking_ethercat()
{
	if (ethercat_running)
	{
		Digi_Input.dgi = EC_READ_U16(domain1_pd + ch1_inp);
		if (Digi_Input.dg.Emr_SW)
		{
			std::cout << "EMR SET\n";
			std::cout << "Bool is ::" << SET_EMR << "\n";
			SET_EMR = false;
			Motor   = OFF_M;
			Pressure= OFF_M;
			STATE   = EMR_STATE;
			digi_out = (digi_out & (~3));  // clear Motor & Pressure
			digi_out = digi_out | 4;       // EMR LED
			digi_out = digi_out | 8;       // RESET LED
			EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
			di_out = 4;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		}
		if (Digi_Input.dg.RESET_SW && STATE == EMR_STATE)
		{
			STATE = IDLE_STATE;
			digi_out = (digi_out & (~252));  // clear bits 2..7

			printf("RST EMR\n");
			Oil_Filter     = OFF_M;
			Oil_Level      = OFF_M;
			Oil_Temperature= OFF_M;
			Oil_Current    = OFF_M;
			Error_SW       = OFF_M;
			LIMT_COUNTER_DATA = 0;
			//LIMITER_IP      = OFF_M;
			EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
			di_out = 0;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		}

		if (Digi_Input.dg.Filter_SW)
		{
			std::cout << "Filter_SW " << (int)Digi_Input.dg.Filter_SW << "\n";
			std::cout << "LEVEL SET\n";
			Motor     	= OFF_M;
			Pressure  	= OFF_M;
			Oil_Filter	= ON_M;
			STATE  = EMR_STATE;
			std::cout << "EMR ::" << STATE << "\n";
			digi_out = (digi_out & (~3));
			digi_out = digi_out | 16;
			digi_out = digi_out | 4;
			digi_out = digi_out | 8;
			EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
			di_out = 4;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		}

		if (Digi_Input.dg.Oil_Level_SW)
		{
			std::cout << "CURRENT SET\n";
			Motor   = OFF_M;
			Pressure= OFF_M;
			Oil_Level  =  ON_M;
			STATE   = EMR_STATE;
			digi_out = (digi_out & (~3));
			digi_out = digi_out | 32;
			digi_out = digi_out | 4;
			digi_out = digi_out | 8;
			EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
			di_out = 4;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		}

		if (Digi_Input.dg.Error_In_SW)
		{
			std::cout << "ERROR SET\n";
			Motor   = OFF_M;
			Pressure= OFF_M;
			Error_SW= ON_M;
			STATE   = EMR_STATE;
			digi_out = (digi_out & (~3));
			digi_out = digi_out | 64;
			digi_out = digi_out | 4;
			digi_out = digi_out | 8;
			EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
			di_out = 4;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		}

		if (Digi_Input.dg.Over_Current_SW)
		{
			std::cout << "FILTER SET\n";
			Motor   = OFF_M;
			Pressure= OFF_M;
			Oil_Current = ON_M;
			STATE   = EMR_STATE;
			digi_out = (digi_out & (~3));
			digi_out = digi_out | 128;
			digi_out = digi_out | 4;
			digi_out = digi_out | 8;
			EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
			di_out = 4;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		}

#if 0
		if (Digi_Input.dg.ALM)
		{	
			STATE   = EMR_STATE;
			printf("ALR EMR\n");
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
			digi_out     = 0;    // Clearing the Digital output of the First EL2008
			digi_out    |= 4;   // EMR indicator
			digi_out    |= 8;   // RESET indicator
			di_out = 4;
			EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			//EC_WRITE_S16(domain1_pd + ao3, V_to_raw(0.0));
		}
#endif

	}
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
/*
   void send_domain()
   {
//ecrt_domain_queue(domain1);
//ecrt_master_send(master);
}*/
void send_domain()
{
	uint64_t start = get_time_ns();
	ecrt_domain_process(domain1);
	uint64_t end = get_time_ns();

	uint64_t elapsed_ns = end - start;
	/*
	printf("=== ecrt_domain_process time: %" PRIu64 " ns (%.6f ms) ===\n",
	elapsed_ns,
	(double)elapsed_ns / 1000000.0);
	*/
}


/*Send the Actuator position data*/
void SendPosition(int16_t angle)
{
	if(angle > 26209 )
	{
		HomingAO = 26209;
		//EC_WRITE_S16(domain1_pd + ao1, 26209);
	}else if(angle < -26209){

		HomingAO = -26209;
		//EC_WRITE_S16(domain1_pd + ao1, -26209);
	}else{
		HomingAO = angle;
		//EC_WRITE_S16(domain1_pd + ao1, angle);
	}
	//std::cout<<"Recived Angle is ::"<<angle<<"Converted voltage is ::"<<volt<<"\n";
	//std::cout<< EC_READ_S16(domain1_pd + ao1)<<"\n";
}

void SetIDLEHoming(int16_t angle)
{
	HomingAO = angle;
}

void update_value()
{
	A0_Temp = EC_READ_S16(domain1_pd + ai1);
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
	//EC_WRITE_S16(domain1_pd + ecat_02_1,a3_Temp);
	//EC_WRITE_S16(domain1_pd + ao2,a3_Temp);
	//EC_WRITE_S16(domain1_pd + ecat_02_2,a3_Temp);
	//EC_WRITE_S16(domain1_pd + ao3,a3_Temp);
}
/*Sends the Plant LVDT Value via the BNC terminal*/
void SendLVDT()
{
	EC_WRITE_S16(domain1_pd + ao4,a4_Temp);
	//EC_WRITE_S16(domain1_pd + ecat_03_2,a4_Temp);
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
void Temperature()
{
    int16_t raw = EC_READ_S16(domain1_pd + ai1);
    if (raw < 23050) raw = 23050;
    if (raw > 28050) raw = 28050;
    float temperature = -20.0f + ((raw - 23050.0f) * 100.0f / 5000.0f);
    temperature = roundf(temperature * 10.0f) / 10.0f;
    float voltage = (float)raw * 10.0f / 32767.0f;
    CURRENT_TEMPERATURE = temperature;
    //printf("Temp Sensor → Raw: %6d | Voltage: %7.3f V | Temp: %6.1f °C\n",raw, voltage, temperature);

	if (temperature >= 55.0f && Oil_Temperature == OFF_M)
	{
    		Oil_Temperature = ON_M;
    		STATE = EMR_STATE;
   		//SET_EMR = true;
		printf("\n HIGH TEMP → EMR\n");
	}
      else if (temperature < 53.0f && Oil_Temperature == ON_M)
	{
    		Oil_Temperature = OFF_M;
    		printf("\n Temp normal\n");
	}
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

/*get the Plant LVDT Value*/
int getLVDT()
{
	return getPlantLVDT();
}
bool Lc_Check()
{
    /* ---------- PDO READ ---------- */
    int32_t value = EC_READ_S32(domain1_pd + load_cell_val);
    uint16_t status = EC_READ_U16(domain1_pd + load_cell_status);
    bool is_error     = (status & 0x0040);
    bool data_invalid = (status & 0x0008);
    /* ---------- SDO READ ---------- */
    ec_request_state_t sdo_state = ecrt_sdo_request_state(lc_ext_ref_req);
    if (sdo_state == EC_REQUEST_SUCCESS)
    {
        uint8_t sdo_data = EC_READ_U8(ecrt_sdo_request_data(lc_ext_ref_req));
        loadcell_ext_ref_fault = (sdo_data > 0);
    }
    if ((lc_cycle_counter % LC_SDO_CHECK_INTERVAL == 0) &&
        (sdo_state != EC_REQUEST_BUSY))
    {
        ecrt_sdo_request_read(lc_ext_ref_req);
    }
    lc_cycle_counter++;
    /* ---------- FINAL FAULT CHECK ---------- */
    if (is_error || data_invalid || loadcell_ext_ref_fault)
    {
        return false;
    }
    return true;
}
float getLoad()
{
	float f_value = *((float *)(domain1_pd + load_cell_float_val));;
	float LC_OUT = (f_value * -1.0f) ;
	//float  filtered_lc_val = Dist_EMAmovingAverage(LC_OUT,0.5);
	//printf("LC_OUT:%.2f filtered_lc_val:%.2f\n",LC_OUT,filtered_lc_val);
	return LC_OUT;
}

/*float getLoad_N()
  {
  int32_t raw = getLoad();
  constexpr float N_PER_COUNT = 9.80665f / 1100.0f;
  return raw * N_PER_COUNT;
  }*/
void El3356_tare() {
    if (STATE != IDLE_STATE || Load_Cell != ON_M) 
    {
        printf("[CALIBRATION] Rejected: Ensure system is IDLE and Load Cell is connected.\n");
        return;
    }

    uint32_t abort_code;
    int32_t raw_current_val = 0; 
    int32_t raw_zero = 0;
    size_t size = sizeof(int32_t);
    printf("\n--- EL3356 RAW SENSOR TARE START ---\n");
    if (ecrt_master_sdo_upload(master, 9, 0x8000, 0x22, (uint8_t *)&raw_current_val, 4, &size, &abort_code) >= 0)
    {
        printf(" Old Raw Tare: %d\n", raw_current_val);
    }
    ecrt_master_sdo_download(master, 9, 0x8000, 0x22, (uint8_t *)&raw_zero, 4, &abort_code);
    usleep(50000); 

    if (ecrt_master_sdo_upload(master, 9, 0x6000, 0x11, (uint8_t *)&raw_current_val, 4, &size, &abort_code) < 0)
    {
        printf("Failed to read raw sensor value.\n");
        return;
    }
    printf(" Captured Raw Offset: %d\n", raw_current_val);

    if (ecrt_master_sdo_download(master, 9, 0x8000, 0x22, (uint8_t *)&raw_current_val, 4, &abort_code) >= 0)
    {
        printf(" New Raw Tare Applied Successfully.\n");
    }

    printf("--- EL3356 ZERO OFFSET COMPLETE ---\n\n");
}
void Ethercat_Run()
{
	if (STATE == RUNNING_STATE ||STATE == IDLE_STATE || STATE == LOCK_STATE || STATE == EMR_STATE)
	{
		IDLE_Ethercat_Check();
	}
	if (!sending && ethercat_running)
	{
		ecrt_master_receive(master);
		ecrt_domain_process(domain1);
		int32_t load_raw = EC_READ_S32(domain1_pd + load_cell_val);
		bool lvdt_ok = Lvdt_Check();
		if(!lvdt_ok)
			{
			    LVDT = OFF_M;
			    //STATE = STOP_STATE;
			    //printf("\n LVDT = %s Sensor is Not CONNECTED And Exitation current is = %0.3f mA\n",lvdt_current_mA);
			}
		else		
			{
    			       LVDT = ON_M;
			      // printf("\n LVDT = %s LVDT Sensor is CONNECTED And Exitation current is = %0.3f mA\n",lvdt_current_mA);
			}
		 bool lc_ok = Lc_Check();
		 if (!lc_ok)
			{
    			     Load_Cell = OFF_M;
			     //STATE = STOP_STATE;
    			     //printf("Load Cell = %s Physical Connection Lost!\n,");
			}
	         else
			{
    			     Load_Cell = ON_M;
		            // printf("\n Load cell = %s Is Connected\n");
			}
		if(STATE != EMR_STATE)
		{
			Encoder   = ON_M;
			JOG_VALUE = EC_READ_S32(domain1_pd + encoder_values);
			//printf("the encoder value is %d \n",JOG_VALUE);
		}
		EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
		EC_WRITE_S16(domain1_pd + ao3, V_to_raw(+10.0));
		Lvdt_to_Bnc();
		Temperature();
		//EC_WRITE_S16(domain1_pd + ao2, (float)(getLVDTpos() * 3282.0f));
		//EC_WRITE_S16(domain1_pd + ao2,((float)(LVDT_VAL / LVDT_RESOLUTION)*3282));
		if (STATE == RUNNING_STATE ||STATE == IDLE_STATE || STATE == LOCK_STATE || STATE == EMR_STATE)
		{
			IDLE_Ethercat_Check();
		}
		if (STATE != RUNNING_STATE){
			//std::cout<<"\tSTATE == LEARNING_STATE\n";
			idle_st   = GUIConnect_obj.GetST_FromJson();
			RUN_COUNTER_DATA = 0;
			gain_update();
			Position_PI(ST_);
		}
		if (STATE == STOP_STATE)
		{
			if (!PRESSURE)
			{
				Digi_Input.dgi = EC_READ_U16(domain1_pd + ch1_inp);
				JOG_VALUE = EC_READ_U32(domain1_pd + encoder_values);
				//digi_out = digi_out & (253);
				EC_WRITE_U8(domain1_pd + ch5_out, digi_out);
				//Pressure = OFF_M;
				//di_out = 0;
				EC_WRITE_U8(domain1_pd + Servo_pin, di_out);
			}
		}
		if(STATE == IDLE_STATE)
		{
			LOADCELL_Zero_set();
			EC_WRITE_S16(domain1_pd + ao1, HomingAO);

		}
		EC_WRITE_S16(domain1_pd + ao1, HomingAO);
		/*Add the PID Code here*/
		ecrt_domain_queue(domain1);
		ecrt_master_send(master);
	}
}
