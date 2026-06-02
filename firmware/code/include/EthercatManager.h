#include "../global.h"

#ifndef EtherCATManager
#define EtherCATManager

int init_ethercat();

void SendPosition(int16_t angle);
void SendLoad();
void SendLVDT();
void IDLE_Ethercat_Check();
void Ethercat_Run();
void emr_checking_ethercat();

int16_t gettemperature();
int16_t getPlantActuator();
int getPlantLoad();
int getPlantLVDT();
float getLoad();
int getLVDT();


void El3356_tare();
void LVDT_Zero_Set();
void LOADCELL_Zero_set();
float getLVDTpos();
void recv_domain();
void send_domain();
void SendLoad();
void SendLVDT();
bool Lvdt_Check(); // For LVDt Connection check
bool Lc_Check(); // For Load cell conection check
void SetIDLEHoming(int16_t angle);

void SendPlantLoad();
void SendPlantLVDT();
void StopMach();

void UpdatePlantLoad(float load_val);
void UpdatePlantLVDT(float displacement_val);
void update_value();
void check_states();
extern bool sending;

#pragma pack(1)
typedef struct {
    uint8_t No_Of_samp;
    int error : 1;
    int under_range : 1;
    int over_range : 1;
    int empty_1 : 1;
    int diag : 1;
    int TXpdo_state : 1;
    int input_C_C : 2;
    int empty_2 : 16;
    int sub_Index_001 : 32;
    int low : 32;
    int high : 32;
}EL3751_t;

typedef struct{
	uint8_t INPUT_01:1;
	uint8_t INPUT_02:1;
	uint8_t INPUT_03:1;
	uint8_t INPUT_04:1;
	uint8_t INPUT_05:1;
	uint8_t INPUT_06:1;
	uint8_t INPUT_07:1;
	uint8_t INPUT_08:1;
}EL1008_t;


typedef struct{
	uint8_t OUTPUT_01:1;
	uint8_t OUTPUT_02:1;
	uint8_t OUTPUT_03:1;
	uint8_t OUTPUT_04:1;
	uint8_t OUTPUT_05:1;
	uint8_t OUTPUT_06:1;
	uint8_t OUTPUT_07:1;
	uint8_t OUTPUT_08:1;
}EL2008_t;

typedef struct {
    uint8_t Input_01:1;
    uint8_t Input_02:1;
    uint8_t Input_03:1;
    uint8_t Input_04:1;
}EL1004_t;

typedef struct {
    uint8_t cmd : 8;
    int sub_index_1 : 1;
    int sub_index_2 : 1;
    int sub_index_3 : 1;
    int sub_index_4 : 1;
    int empty : 4;
    uint16_t CRC0:16;
    uint16_t Connection_ID:16;
}EL1904_t;


typedef struct{
	uint8_t Underrange_01:1;
	uint8_t Overrange_01:1;
	uint8_t Limit_1:2;
	uint8_t Limit_2:2;
	uint8_t Error_01:1;
	uint8_t empty01:7;
	uint8_t TxPDO_State_01:1;
	uint8_t TxPDO_Toggle_01:1;
	int32_t Value_01;
	uint8_t Underrange_02:1;
	uint8_t Overrange_02:1;
	uint8_t Limit1:2;
	uint8_t Limit2:2;
	uint8_t Error_02:1;
	uint8_t empty02:7;
	uint8_t TxPDO_State_02:1;
	uint8_t TxPDO_Toggle_02:1;
	int32_t Value_02;
}EL3602_t;


/**
   SM3 inputs
     addr b   index: sub bitl data_type    name
  [0x0014.0] 0x0000:0x00 0x01
  [0x0014.1] 0x6000:0x02 0x01 BOOLEAN      Overrange
  [0x0014.2] 0x0000:0x00 0x01
  [0x0014.3] 0x6000:0x04 0x01 BOOLEAN      Data invalid
  [0x0014.4] 0x0000:0x00 0x02
  [0x0014.6] 0x6000:0x07 0x01 BOOLEAN      Error
  [0x0014.7] 0x6000:0x08 0x01 BOOLEAN      Calibration in progress
  [0x0015.0] 0x6000:0x09 0x01 BOOLEAN      Steady state
  [0x0015.1] 0x0000:0x00 0x04
  [0x0015.5] 0x6000:0x0E 0x01 BOOLEAN      Sync error
  [0x0015.6] 0x0000:0x00 0x01
  [0x0015.7] 0x6000:0x10 0x01 BOOLEAN      TxPDO Toggle
  [0x0016.0] 0x6000:0x11 0x20 INTEGER32    Value
 */

typedef struct{
	uint8_t :1;
	uint8_t OverRange:1;
	uint8_t :1;
	uint8_t DataInvalid:1;
	uint8_t :2;
	uint8_t Error:1;
	uint8_t CalibrationInProgress:1;
	uint8_t SteadyState:1;
	uint8_t :4;
	uint8_t SyncError:4;
	uint8_t :1;
	uint8_t Toggle:1;
	uint32_t Value;
}EL3356_t;

typedef struct{
	uint8_t bit01:1;
	uint8_t bit02:1;
	uint8_t bit03:1;
	uint8_t bit04:1;
	uint8_t bit05:1;
	uint8_t bit06:1;
	uint8_t bit07:1;
	uint8_t bit08:1;
}IDLE_input_t;

typedef union
{
	IDLE_input_t IDLE_dt;
	uint8_t data;
}byte_to_bit_t;

#pragma pack(0)

extern EL3751_t *EL3751_dt;
extern EL1904_t *EL1904_dt;
extern EL1004_t *EL1004_3_dt;
extern EL1004_t *EL1004_5_dt;
extern EL3602_t *EL3602_dt;
extern EL1008_t *EL1008_dt;
extern EL2008_t *EL2008_dt;
extern EL3356_t *EL3356_dt;

#endif
