#include "../global.h"
#include "../global_02.h"
#include "EthercatManager.h"
#include "GainCsv.h"
#include "User_GainCsv.h"

#include <queue>

#define LC_DT 0.001f

#define TIME 0.001
#define ERROR_DISTANCE -00.00
#define valve_bias -0.00
#define DYNAMIC_GAIN

// ================== USER CONFIG ==================
#define SS_BUFFER_SIZE 20
#define SETTLE_SAMPLES 50

#define ERROR_TOL 0.1f          // tighter tolerance
#define AMP_CHANGE_TOL 0.5f     // detect change (10 → 10.5 mm)

// ---------------- GLOBAL BUFFERS ----------------
#define SIZE 10

float StTime[1][SIZE] = {0};
float StAngle[1][SIZE] = {0};
float StDisplacement[1][SIZE] = {0};

// LUTReader lut;
LUTReader lut_kp_pos, lut_ki_pos, lut_kp_neg, lut_ki_neg;
UserGainReader GainLUT;

struct timespec time_cs,tm_m,prev_tm_m,start_tm;

int total_error =0,prev_error=0,diff_error =0;
float kp = 0.04,ki=0.001, kd=0.00,DT=0.00;
float kff = 0.05f;
float ff_gain = 0.0009f;


float kp_constant = 0.045;
float ki_constant = 0.0;

float wave_integral = 0.0f;

static bool initialized = false;
static double current_ema = 0;

static int first_call = 1;
int16_t Raw_voltage = 0;

float kp_pos;
float ki_pos;
float kp_neg;
float ki_neg;

// Gain variable from user gain selection :
float KP;
float KI;

// Set_point varying variables 
float gain_boost_pos = 1.5f;
float gain_boost_neg = 2.5f;

// ===== Auto Gain =====
int nModificatorIndex_Pos = 0;

int nModificatorIndex_Pos_Pos = 0;
int nModificatorIndex_Pos_Neg = 0;

// for ksp 
float prev_amp = 0;

int pos_locked = 0;
int neg_locked = 0;

int pos_good_count = 0;
int neg_good_count = 0;

// ===== Peak Detection =====
float peak_max = -1e9;
float peak_min =  1e9;
float time_in_half_cycle = 0;

// ===== Timing =====
int sample_count = 0;
int samples_per_cycle = 1000;


float prev_amp_pos = 0.0f;
float prev_amp_neg = 0.0f;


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

constexpr double kp_table[] = {
	-0.115,  // 0 mm
	-0.305,  // 1 mm
	-0.315,  // 2 mm
	-0.115,  // 3 mm
	-0.115,  // 4 mm
	-0.115,  // 5 mm
	-0.115,  // 6 mm
	-0.115,  // 7 mm
	-0.115,  // 8 mm
	-0.115,  // 9 mm
	-0.115   // 10 mm

};
constexpr int KP_SIZE = sizeof(kp_table) / sizeof(kp_table[0]);

double interpolate_kp(float SV)
{
	if (SV <= 0.0f)
		return kp_table[0];

	int idx = (int)SV;
	if (idx >= KP_SIZE - 1)
		return kp_table[KP_SIZE - 1];

	double kp1 = kp_table[idx];
	double kp2 = kp_table[idx + 1];

	double frac = SV - idx;

	return kp1 + frac * (kp2 - kp1);
}

/*
 * Servo_motor gain values:
 constexpr double LUT[16][11] = {

//mm\hz  0	 1       2       3       4       5       6       7      8     9    10 
{  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN }, // 0
{  NAN, -0.08,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN,  NAN }, // 1
{  NAN, -0.115, -0.185, -0.215, -0.255, -0.315, -0.425, -0.575,  NAN,  NAN,  NAN }, // 2
{  NAN, -0.250, -0.175, -0.225, -0.255, -0.315, -0.425, -0.565,  NAN,  NAN,  NAN }, // 3
{  NAN, -0.134, -0.18,-0.205, -0.248,-0.325, -0.425, -0.565, NAN,  NAN,  NAN }, // 4
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305, -0.425, -0.56,  NAN,  NAN,  NAN }, // 5
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305, -0.415, -0.565,  NAN,  NAN,  NAN }, // 6
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305, -0.415, -0.565,  NAN,  NAN,  NAN }, // 7
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305, -0.405, -0.575,  NAN,  NAN,  NAN }, // 8
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305, -0.405, -0.575,  NAN,  NAN,  NAN }, // 9
{  NAN, -0.135, -0.175, -0.205, -0.24, -0.305, -0.605, -0.625,  NAN,  NAN,  NAN }, // 10
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305, -0.685, -0.705,  NAN,  NAN,  NAN }, // 11
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305, -0.745, -0.855,  NAN,  NAN,  NAN }, // 12
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305,  NAN,   NAN,   NAN,  NAN,  NAN }, // 13
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305,  NAN,   NAN,   NAN,  NAN,  NAN }, // 14
{  NAN, -0.135, -0.175, -0.205, -0.245, -0.305,  NAN,   NAN,   NAN,  NAN,  NAN }  // 15

};
*/

/* Hydraulic system gain values: */
constexpr double LUT[49][11] = {

	//mm\hz	    0	  1     2      3       4       5      6       7       8     9    10 
	{  NAN,  NAN,  NAN,   NAN,    NAN,    NAN,   NAN,    NAN,    NAN,  NAN,  NAN },	// 0
	{  NAN,  NAN,  NAN,   NAN,    NAN,    NAN,   NAN,    NAN,    NAN,  NAN,  NAN }, // 1
	{  NAN, -0.2, -0.20, -0.22, -0.255, -0.315, -0.425, -0.575, NAN,  NAN,  NAN }, 	// 2
	{  NAN, -0.2, -0.20, -0.22, -0.255, -0.315, -0.425, -0.565, NAN,  NAN,  NAN }, 	// 3
	{  NAN, -0.2, -0.20, -0.22, -0.248, -0.325, -0.425, -0.565,  NAN,  NAN,  NAN }, // 4
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.425, -0.56,  NAN,  NAN,  NAN }, 	// 5
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.415, -0.565, NAN,  NAN,  NAN }, 	// 6
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.415, -0.565, NAN,  NAN,  NAN }, 	// 7
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.405, -0.575, NAN,  NAN,  NAN }, 	// 8
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.405, -0.575, NAN,  NAN,  NAN }, 	// 9
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.605, -0.625,  NAN,  NAN,  NAN }, // 10
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.685, -0.705, NAN,  NAN,  NAN },	// 11
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.745, -0.855, NAN,  NAN,  NAN }, 	// 12
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,    NAN,   NAN,  NAN,  NAN }, 	// 13
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,    NAN,   NAN,  NAN,  NAN }, 	// 14
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,    NAN,   NAN,  NAN,  NAN },  // 15
	{  NAN, -0.2, -0.20, -0.22, -0.255, -0.315, -0.425, -0.575, NAN,  NAN,  NAN }, 	// 16
	{  NAN, -0.2, -0.20, -0.22, -0.255, -0.315, -0.425, -0.565, NAN,  NAN,  NAN }, 	// 17
	{  NAN, -0.2, -0.20, -0.22, -0.248, -0.325, -0.425, -0.565, NAN,  NAN,  NAN }, 	// 18
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.425, -0.56,  NAN,  NAN,  NAN }, 	// 19
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.415, -0.565, NAN,  NAN,  NAN }, 	// 20
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.415, -0.565, NAN,  NAN,  NAN }, 	// 21
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.405, -0.575, NAN,  NAN,  NAN }, 	// 22
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.405, -0.575, NAN,  NAN,  NAN }, 	// 23
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.605, -0.625,  NAN,  NAN,  NAN }, // 24
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.685, -0.705, NAN,  NAN,  NAN },	// 25
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.745, -0.855, NAN,  NAN,  NAN }, 	// 26
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,   NAN,    NAN,  NAN,  NAN }, 	// 27
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,   NAN,    NAN,  NAN,  NAN }, 	// 28
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,   NAN,    NAN,  NAN,  NAN },  // 29
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,   NAN,    NAN,  NAN,  NAN },  // 30
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.685, -0.705, NAN,  NAN,  NAN },	// 31
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.745, -0.855, NAN,  NAN,  NAN }, 	// 32
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,    NAN,   NAN,  NAN,  NAN }, 	// 33
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,    NAN,   NAN,  NAN,  NAN }, 	// 34
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,    NAN,   NAN,  NAN,  NAN },  // 35
	{  NAN, -0.2, -0.20, -0.22, -0.255, -0.315, -0.425, -0.575, NAN,  NAN,  NAN }, 	// 36
	{  NAN, -0.2, -0.20, -0.22, -0.255, -0.315, -0.425, -0.565, NAN,  NAN,  NAN }, 	// 37
	{  NAN, -0.2, -0.20, -0.22, -0.248, -0.325, -0.425, -0.565, NAN,  NAN,  NAN }, 	// 38
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.425, -0.56,  NAN,  NAN,  NAN }, 	// 39
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.415, -0.565, NAN,  NAN,  NAN }, 	// 40
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.415, -0.565, NAN,  NAN,  NAN }, 	// 41
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.405, -0.575, NAN,  NAN,  NAN }, 	// 42
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.405, -0.575, NAN,  NAN,  NAN }, 	// 43
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.605, -0.625,  NAN,  NAN,  NAN }, // 44
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.685, -0.705, NAN,  NAN,  NAN },	// 45
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305, -0.745, -0.855, NAN,  NAN,  NAN }, 	// 46
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,   NAN,    NAN,  NAN,  NAN }, 	// 47
	{  NAN, -0.2, -0.20, -0.22, -0.245, -0.305,  NAN,   NAN,    NAN,  NAN,  NAN } 	// 48	

};

double getValue(int mm, int hz)
{
	if (mm < 0 || mm > 48 || hz < 1 || hz > 10)
		return NAN;
	std::cout<<"\t"<<"mm = "<<mm <<",Hz = "<<hz<<",Gain = "<<LUT[mm][hz]<<"\n";
	return LUT[mm][hz];
}



/*constexpr double LUT_LC[51][11] = {
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 0 N
	{NAN, -0.4, -0.6, -0.821, -1.1, -0.789, NAN, NAN, NAN, NAN, NAN}, // 1 N
	{NAN, -0.514, -0.699, -0.891, -1.1, NAN, NAN, NAN, NAN, NAN, NAN}, // 2 N
	{NAN, -0.559, -0.78, -0.938, -1.2, NAN, NAN, NAN, NAN, NAN}, // 3 N
	{NAN, -0.669, -0.776, -0.953, -1.1, NAN, NAN, NAN, NAN, NAN, NAN}, // 4 N
	{NAN, -0.69, -0.83, -0.999, -1.141, NAN, NAN, NAN, NAN, NAN, NAN}, // 5 N
	{NAN, -0.76, -0.64, -0.569, -0.5, NAN, NAN, NAN, NAN, NAN, NAN}, // 6 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 7 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 8 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 9 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 10 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 11 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 12 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 13 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 14 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 15 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 16 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 17 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 18 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 19 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 20 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 21 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 22 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 23 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 24 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 25 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 26 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 27 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 28 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 29 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 30 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 31 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 32 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 33 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 34 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 35 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 36 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 37 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 38 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 39 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 40 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 41 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 42 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 43 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 44 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 45 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 46 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 47 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 48 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 49 N
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN} // 50 N
};*/
constexpr double LUT_LC[11][16] = {
	{NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN}, // 0 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 1 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 2 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 3 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 4 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 5 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 6 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 7 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 8 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}, // 9 KN
	{NAN, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1, -0.1}  // 10 KN
};

double getLCValue(int force, int hz) {
	if (force < 0 || force > 10 || hz < 0 || hz > 10)
		return NAN;
	// std::cout << "\t" << "Force = " << force << "N, Hz = " << hz<< ", Gain = " << LUT_LC[force][hz] << "\n";
	return LUT_LC[force][hz];
}

void IDLE_pop_fill()
{
	for(int i=0;i< d_dt.size();i++)
	{
		d_dt.pop();
	}

	for(int i=0;i<20;i++)
	{
		d_dt.push(ST_);
	}
}

// Function to compute the Exponential Moving Average (EMA)
static double EMAmovingAverage(double value,double alpha) {
	if (!initialized) {
		// Initialize with the first value
		current_ema = value;
		initialized = true;
	} else {
		// Update the EMA
		alpha = 0.1;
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

/*
   int16_t Voltage_to_raw(double v) {
   if (v > 10.0) v = 10.0;
   if (v < -10.0) v = -10.0;
   Raw_voltage = (int16_t)(v * 3276.7);
   return Raw_voltage;
   }
   */

int16_t Voltage_to_raw(double v)
{
	if (v > 10.0) v = 10.0;
	if (v < -10.0) v = -10.0;

	double scale = 32767.0 / 10.0;

	Raw_voltage = (int16_t)(v * scale + (v >= 0 ? 0.5 : -0.5));
	return Raw_voltage;
}

static double pos_integral = 0.0;

/*
   double Position_PI(double ref)
   {
   static double kp = -0.18;
   static double ki = -0.003;
   static double prev_err = 0.0;
   static double integral = 0.0;

   double act = getLVDTpos();

   double err = ref - act;
   integral += err * 0.001;
   double deriv = err - prev_err;

   double out = kp * err + ki * integral;
//double out = valve_bias + (kp * err);

// Anti-windup 
if(out < 1.0 && out > -1.0)
{
integral += err * 0.001;
}

if (out > 1.0) 	out = 1.0;
if (out < -1.0) out = -1.0;

printf("Expected=%2.1f Actual=%2.1f Error=%2.1f kp=%.3f ki=%.3f \n", ref, act, err, kp ,ki);

//printf("Constant PID::Expected=%8.3f Actual=%8.3f Error=%8.3f AO=%d\n", ref,(float)getLVDTpos(),err,out);
prev_err = err;
return out;
}
*/

double Position_PI(double ref)
{
	//static double kp = 0.04;
	//static double ki = 0.001;
	static double kv = 0.0;

	static double integral = 0.0;
	static double prev_pos = 0.0;

	double pos = getLVDTpos();
	double err = ref - pos;

	/* velocity estimation */
	double vel = (pos - prev_pos) / 0.001;

	/* integral */
	integral += err * 0.001;

	/* control system */


	kp_constant = 0.045;
	if(fabs(err) < 2){
		ki_constant = 0.0004;
		//printf("const err < 2 Ki  activated with %f, error =%f\n",ki_constant,err);
	}
	else {
		integral = 0;
		ki_constant = 0.00;
		//printf("const err > 2 Ki  deactivated with %f, error =%f\n",ki_constant,err);
	}
	//double out = kp_constant * err + ki_constant * integral - kv * vel;
	double out = kp_constant * err + ki_constant * integral;

	/* saturation */
	if(out > 1.0)  out = 1.0;
	if(out < -1.0) out = -1.0;

	prev_pos = pos;
	//getLoad();

	//printf("Constant :: Ref=%.2f Pos=%.1f Err=%.1f Vel=%.3f Out=%.3f kp=%.3f ki=%.3f\n", ref, pos, err, vel, out, kp_constant, ki_constant);
	return out;
}
double Force_PI(double ref)
{
    static double integral = 0.0;
    static double prev_load = 0.0;

    double load = getLoad();            // actual force in kN
    double err  = ref - load;           // error in kN
    //integral += err * 0.001;            // DT = 1 ms
    float kp_force = 0.2f;
    float ki_force = 0.02f;
    if (fabs(err) < 2.0)               // within 0.2 kN → activate ki
    {
       // ki_force = 0.0004;
       integral += err * 0.001;
    }
    else
    {
        integral = 0.0;                 // reset integral when far from target
    }
    double out = (kp_force * err) + (ki_force * integral);
    //double out = kp_force * err + ki_force * integral;
    //if (out >  10.0) out =  10.0;
    //if (out < -10.0) out = -10.0;
    if (out > 10.0) {
        out = 10.0;
        integral -= err * 0.001; // prevent further growth
    }
    if (out < -10.0) {
        out = -10.0;
        integral -= err * 0.001;
    }
    prev_load = load;
    printf("Force_PI: Ref=%.3f kN | Act=%.3f kN | Err=%.3f kN | Out=%.3f V\n",ref, load, err, out);
    return out;
}

double estimate_velocity(double pos, double dt)
{
	static double prev_pos = 0;
	static double vel = 0;

	double raw_v = (pos - prev_pos) / dt;

	const double alpha = 0.01;
	vel = alpha * raw_v + (1.0 - alpha) * vel;

	prev_pos = pos;
	return vel;
}

double interpolation_func(double X)
{
	double X1;double X2;double Y1;double Y2;
	double INPUT_TABLE[8] = {0,0.02,0.05,0.08,0.10,0.15,0.20,0.25};
	double OUTPUT_TABLE[8] = {-0.1,-0.20,-0.35,-0.47,-0.52,-0.60,-0.7,-0.8};
	if(X <= INPUT_TABLE[0])
	{
		return OUTPUT_TABLE[0];
	}
	else if(X >= INPUT_TABLE[7])
	{
		return OUTPUT_TABLE[7];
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

// ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

/*
 * LVDT PID Control Implementation
 * Reference: SKK-SW-SRS-001 v1.0 (2026-02-22)
 * Covers: REQ-ASC-001, REQ-GAIN-001, REQ-INDEX-001,
 *         REQ-DELTA-001, REQ-SAFE-001, REQ-OSC-001,
 *         REQ-PI-001, REQ-PI-BASE-001
 * Scope: LVDT (Position control mode) only
 */


/* ============================================================
 * REQ-GAIN-001 – Gain Adjustment Structure
 * Ksp_base = 1.0
 * nModificatorIndex range: -100 to +100
 * Linear table: index -100 -> 0.5, 0 -> 1.0, +100 -> 1.5
 * ============================================================ */
#define KSP_BASE       1.0f
#define INDEX_MIN     -250
#define INDEX_MAX      250
#define GOOD_COUNT_MAX 2       // cycles before locking


/* Linear lookup table: 201 entries, index -100..+100
 * aKpKiModificator[i+100] for index i
 * REQ-GAIN-001: linear between 0.5 and 1.5             */
static float aKpKiModificator[501];

static void init_modificator_table(void)
{
	for (int i = INDEX_MIN; i <= INDEX_MAX; i++)
	{
		/* Linear interpolation:
		 * index -100 -> 0.5
		 * index    0 -> 1.0
		 * index +100 -> 1.5                            */
		aKpKiModificator[i + 250] = 1.0f + (i / 100.0f) * 0.5f;
	}
}

/* Active Ksp values
 * REQ-GAIN-001: Ksp_Pos_Active = Ksp_base x table[index] */
static float get_Ksp_Pos_Pos(void)
{
	//std::cout<<"Ksp_pos ="<<KSP_BASE * aKpKiModificator[nModificatorIndex_Pos_Pos + 150]<<"\n";
	return KSP_BASE * aKpKiModificator[nModificatorIndex_Pos_Pos + 250];
}

static float get_Ksp_Pos_Neg(void)
{
	//std::cout<<"Ksp_neg ="<<KSP_BASE * aKpKiModificator[nModificatorIndex_Pos_Neg + 150]<<"\n";
	return KSP_BASE * aKpKiModificator[nModificatorIndex_Pos_Neg + 250];
}

/* ============================================================
 * REQ-DELTA-001 – Δ (RangeFactor) Determination
 * Position control mode:
 *   if 5% of amplitude <= 1 mm  -> delta = 1 mm
 *   if 5% of amplitude >  1 mm  -> delta = 5% of amplitude
 * ============================================================ */
static float calculate_delta(float amplitude)
{
	float d = 0.005f * fabsf(amplitude);
	if (d <= 0.1f) d = 0.1f;
	return d;
}

/* ============================================================
 * REQ-INDEX-001 – nModificatorIndex Update Logic
 * Peak-based, once per period, near zero-crossing.
 * +1 if peak < (amplitude - delta)
 * -1 if peak > (amplitude + delta)
 *  0 if within range
 * Range clamped to -100..+100
 * ============================================================ */
/*
   static void update_index(int *index, float peak, float amplitude)
   {
   float delta = calculate_delta(amplitude);
   printf("update_index: peak=%.3f amp=%.3f delta=%.3f index=%d\n", peak, amplitude, delta, *index);

   if (peak < amplitude - delta)
   {
   (*index)++;
   if (*index > INDEX_MAX) *index = INDEX_MAX;
   printf("\t index++ = %d\n", *index);
   }
   else if (peak > amplitude + delta)
   {
   (*index)--;
   if (*index < INDEX_MIN) *index = INDEX_MIN;
   printf("\t index-- = %d\n", *index);
   }

   printf("Delta =%f Index =%d",delta,index);

// else: within tolerance, no change
}
*/

/*
   static int get_step_from_error(float error, float amplitude)
   {
   if (amplitude == 0.0f) return 1;

   float error_pct = fabsf(error) / fabsf(amplitude) * 100.0f;

// Stage 2 — fine correction: just +1/-1
if (error_pct <= 5.0f)
return 1;

// Stage 1 — coarse correction: formula based
float x = sqrtf(fabsf(error) / (1.5f * fabsf(amplitude)));
int step = (int)(x * 100.0f);
if (step < 1)   step = 1;
if (step > 100) step = 100;
std::cout<<"step ="<<step<<"\n";
return step;
}
*/

static int get_step_from_error(float error, float amplitude)
{
	if (amplitude == 0.0f) return 1;

	float error_pct = fabsf(error) / fabsf(amplitude) * 100.0f;

	// Stage 2 — fine correction:
	if (error_pct <= 5.0f)
		return 1;

	// Stage 1 — coarse correction: formula based
	float x = sqrtf(fabsf(error) / (1.5f * fabsf(amplitude)));
	int step = (int)(x * 100.0f);
	if (step < 1)   step = 1;
	if (step > 10)   step = 30;
	std::cout<<"step ="<<step<<"\n";
	return step;
}

static int get_step_from_error_force(float error, float amplitude)
{
    error = fabsf(error);
    amplitude = fabsf(amplitude);

    if (amplitude <= 0.01f)
        return 1;

    // Fine correction region
    if (error < 0.15f)
    {
	printf("\tHi\n");
        return 1;
    }

    // Coarse correction region
    float error_ratio = error / amplitude;

    int step = (int)(error_ratio * 20.0f);

    // Clamp
    if (step < 2)
        step = 2;

    if (step > 30)
        step = 30;

    std::cout << "FORCE Error = "<< error << " Step = " << step << "\n";
    return step;
}

/*
   static void update_index_with_lock(int *index, float peak,
   float amplitude, int *locked,
   int *good_count, float *prev_amp_local,
   const char *name)
   {
   float delta = calculate_delta(amplitude);
   float error = amplitude - peak;

// amplitude change detection 
if (fabsf(amplitude - *prev_amp_local) > AMP_CHANGE_TOL)
{
 *locked         = 0;
 *good_count     = 0;
 *prev_amp_local = amplitude;
 printf("\t %s unlocked — amplitude changed\n", name);
 }

 if (*locked)
 {
 if (fabsf(error) > 2.0f * ERROR_TOL)
 {
 *locked     = 0;
 *good_count = 0;
 printf("\t %s unlocked for safety\n", name);
 }
 else return;
 }

// within tolerance 
if (fabsf(error) <= ERROR_TOL)
{
(*good_count)++;
printf("\t %s good_count=%d\n", name, *good_count);
if (*good_count >= GOOD_COUNT_MAX)
{
 *locked     = 1;
 *good_count = 0;
 printf("\t %s LOCKED at index=%d\n", name, *index);
 }
 return;
 }

// outside tolerance — adjust 
 *good_count = 0;
 int step = get_step_from_error(error, amplitude);

 if (fabsf(peak) < fabsf(amplitude) - delta)
 {
 (*index) += step;
 if (*index > INDEX_MAX) *index = INDEX_MAX;
 printf("\t %s index += %d → %d\n", name, step, *index);
 }
 else if (fabsf(peak) > fabsf(amplitude) + delta)
 {
 (*index) -= step;
 if (*index < INDEX_MIN) *index = INDEX_MIN;
 printf("\t %s index -= %d → %d\n", name, step, *index);
 }
 }
 */

static void update_index_with_lock(int *index, float peak,
		float amplitude, int *locked,
		int *good_count, float *prev_amp_local,
		const char *name)
{
	float delta = calculate_delta(amplitude);
	float error = fabsf(amplitude - ST_) - fabsf(peak - ST_);
	static int cycles_since_amp_change = 0;

	/* amplitude change detection */
	if (fabsf(amplitude - *prev_amp_local) > AMP_CHANGE_TOL)
	{
		*locked                 = 0;
		*good_count             = 0;
		*prev_amp_local         = amplitude;
		*index                  = 0;
		cycles_since_amp_change = 0;
		printf("\t %s index reset — amplitude changed\n", name);
	}

	cycles_since_amp_change++;

	if (*locked)
	{
		if (fabsf(error) > 2.0f * ERROR_TOL)
		{
			*locked     = 0;
			*good_count = 0;
			printf("\t %s unlocked for safety\n", name);
		}
		else return;
	}

	/* within tolerance */
	if (fabsf(error) <= ERROR_TOL)
	{
		(*good_count)++;
		if (*good_count >= GOOD_COUNT_MAX)
		{
			*locked     = 1;
			*good_count = 0;
			printf("\t %s LOCKED at index=%d\n", name, *index);
		}
		return;
	}

	/* outside tolerance — adjust */
	*good_count = 0;

	int max_step;
	if      (cycles_since_amp_change <= 3) max_step = 1;
	else if (cycles_since_amp_change <= 8) max_step = 3;
	else                                   max_step = 8;

	//int step = get_step_from_error(fabsf(error), fabsf(amplitude - ST_));
	int step;
	if (feedback_file == "Force"){
		step = get_step_from_error_force(fabsf(error),fabsf(amplitude - ST_));
	}
	else{
		step = get_step_from_error(fabsf(error),fabsf(amplitude - ST_));
	}

	if (step > max_step) step = max_step;

	float dist_target = fabsf(amplitude - ST_);
	float dist_actual = fabsf(peak - ST_);

	if (dist_actual < dist_target - delta)
	{
		(*index) += step;
		if (*index > INDEX_MAX) *index = INDEX_MAX;
		printf("\t %s index += %d → %d\n", name, step, *index);
	}
	else if (dist_actual > dist_target + delta)
	{
		(*index) -= step;
		if (*index < INDEX_MIN) *index = INDEX_MIN;
		printf("\t %s index -= %d → %d\n", name, step, *index);
	}
}


/* ============================================================
 * REQ-SAFE-001 – Safety Stop on Gain Limit Condition
 * index = +100 AND peak < amplitude - delta -> stop
 * index = -100 AND peak > amplitude + delta -> stop
 * ============================================================ */

static int bTestStopFlag = 0;   /* global stop flag */

static void check_gain_limit(int index, float peak, float amplitude, const char *mode)
{
	float delta = calculate_delta(amplitude);

	if (index == INDEX_MAX && peak < amplitude - delta)
	{
		bTestStopFlag = 1;
		printf("[SAFETY STOP] %s: index reached +100 but peak (%.3f) < SV - delta (%.3f). Stopping test.\n",
				mode, peak, amplitude - delta);
	}
	else if (index == INDEX_MIN && peak > amplitude + delta)
	{
		bTestStopFlag = 1;
		printf("[SAFETY STOP] %s: index reached -100 but peak (%.3f) > SV + delta (%.3f). Stopping test.\n",
				mode, peak, amplitude + delta);
	}
}

/* ============================================================
 * REQ-OSC-001 – Oscillation Detection & Protection
 *
 * 1. Amplitude Growth Detection
 *    - Window = 1 signal period
 *    - An = (ymax - ymin) / 2 per window
 *    - Rn = (An - An_prev) / An_prev
 *    - If Rn > 0.05 for 10 consecutive periods -> AmplitudeGrowthFlag
 *
 * 2. Phase Difference Detection
 *    - |phase_cmd - phase_meas| >= 150 deg -> PhaseDifferenceFlag
 *
 * OscillationFlag = AmplitudeGrowthFlag OR PhaseDifferenceFlag
 * ============================================================ */

/* --- Amplitude growth state --- */
static float osc_window_max = -1e9f;
static float osc_window_min =  1e9f;
static float osc_prev_amplitude = 0.0f;
static int   osc_growth_count   = 0;
static int   AmplitudeGrowthFlag = 0;

/* --- Phase difference state --- */
static int   PhaseDifferenceFlag = 0;

/* --- Combined --- */
static int   OscillationFlag = 0;

/* Called every sample to track min/max within current window */
static void osc_update_window(float value)
{
	if (value > osc_window_max) osc_window_max = value;
	if (value < osc_window_min) osc_window_min = value;
}

/* Called once per period (at zero-crossing) to evaluate amplitude growth */
static void osc_evaluate_amplitude_growth(void)
{
	float An = (osc_window_max - osc_window_min) / 2.0f;

	if (osc_prev_amplitude > 0.0f)
	{
		float Rn = (An - osc_prev_amplitude) / osc_prev_amplitude;

		if (Rn > 0.05f)
		{
			osc_growth_count++;
			if (osc_growth_count >= 10)
			{
				AmplitudeGrowthFlag = 1;
				printf("[OSC] Amplitude growth detected for 10 consecutive periods. Flag set.\n");
			}
		}
		else
		{
			osc_growth_count = 0;   /* must be consecutive */
			AmplitudeGrowthFlag = 0;
		}
	}

	osc_prev_amplitude = An;

	/* Reset window for next period */
	osc_window_max = -1e9f;
	osc_window_min =  1e9f;
}

/* Phase difference detection.
 * Uses zero-crossing time difference between SV and Act to estimate phase.
 * phase_diff_deg = time_delay * frequency * 360
 * Called once per period.                                          */
static float prev_sv_for_phase  = 0.0f;
static float prev_act_for_phase = 0.0f;
static float sv_zero_cross_time  = 0.0f;
static float act_zero_cross_time = 0.0f;
static float elapsed_time = 0.0f;

static void osc_evaluate_phase_difference(float frequency)
{
	if (frequency <= 0.0f) return;

	float time_delay = fabsf(act_zero_cross_time - sv_zero_cross_time);
	float phase_diff_deg = time_delay * frequency * 360.0f;

	/* Clamp to 0-180 range */
	if (phase_diff_deg > 180.0f) phase_diff_deg = 180.0f;

	if (phase_diff_deg >= 150.0f)
	{
		PhaseDifferenceFlag = 1;
		printf("[OSC] Phase difference %.1f deg >= 150 deg. Flag set.\n", phase_diff_deg);
	}
	else
	{
		PhaseDifferenceFlag = 0;
	}
}

/* OR logic per REQ-OSC-001 */
static void osc_determine(void)
{
	OscillationFlag = AmplitudeGrowthFlag; //|| PhaseDifferenceFlag;

	if (OscillationFlag)
	{
		bTestStopFlag = 1;
		printf("[OSC STOP] Oscillation detected. Test stopped.\n");
	}
}

/* ============================================================
 * Peak tracking (for REQ-INDEX-001 and REQ-OSC-001)
 * ============================================================ */

static void update_peak(float value)
{
	if (value > peak_max) peak_max = value;
	if (value < peak_min) peak_min = value;
}

static void reset_peak()
{
	peak_max = -1e9f;
	peak_min =  1e9f;
}

void reset_ksp_state(void)
{
	nModificatorIndex_Pos_Pos = 0;
	nModificatorIndex_Pos_Neg = 0;

	pos_locked     = 0;
	neg_locked     = 0;
	pos_good_count = 0;
	neg_good_count = 0;

	prev_amp_pos   = 0.0f;
	prev_amp_neg   = 0.0f;

	bTestStopFlag  = 0;

	osc_growth_count    = 0;
	AmplitudeGrowthFlag = 0;
	PhaseDifferenceFlag = 0;
	OscillationFlag     = 0;
	osc_prev_amplitude  = 0.0f;
	osc_window_max      = -1e9f;
	osc_window_min      =  1e9f;

	peak_max = -1e9f;
	peak_min =  1e9f;

	wave_integral = 0.0;
}

/* ============================================================
 * LVDT_PID
 * REQ-ASC-001: AdjustedPosSp = fPosSp x Ksp_Pos_Active
 * REQ-PI-001:  out = kp * error + ki * integral  (D = 0)
 * REQ-INDEX-001: update index at zero-crossing, once per period
 * REQ-SAFE-001:  check gain limits at zero-crossing
 * REQ-OSC-001:   evaluate oscillation at zero-crossing
 * ============================================================ */
int16_t LVDT_PID(float SV)
{
	static struct timespec prev_ts;
	struct timespec now_ts;

	if (first_call)
	{
		init_modificator_table();
		clock_gettime(CLOCK_MONOTONIC, &prev_ts);
		first_call = 0;
	}

	clock_gettime(CLOCK_MONOTONIC, &now_ts);

	double dt = (now_ts.tv_sec  - prev_ts.tv_sec) +
		(now_ts.tv_nsec - prev_ts.tv_nsec) / 1e9;
	prev_ts = now_ts;

	/* If stop flag is set, do not continue */
	if (bTestStopFlag)
	{
		return 0;
	}

	float Act = getLVDTpos();

	/* ── Peak tracking ────────────────────────────────────── */
	update_peak(Act);

	/* ── Oscillation window tracking (REQ-OSC-001) ────────── */
	osc_update_window(Act);

	/* ── Phase zero-cross tracking (REQ-OSC-001) ──────────── */
	elapsed_time += (float)dt;

	if (prev_sv_for_phase < 0.0f && SV >= 0.0f)
		sv_zero_cross_time = elapsed_time;

	if (prev_act_for_phase < 0.0f && Act >= 0.0f)
		act_zero_cross_time = elapsed_time;

	prev_sv_for_phase  = SV;
	prev_act_for_phase = Act;

	/* ── REQ-ASC-001: Adjusted Setpoint ──────────────────── */
	float Ksp = (SV >= ST_) ? get_Ksp_Pos_Pos() : get_Ksp_Pos_Neg();

	float adjusted_SV = ST_ + (SV - ST_) * Ksp;   /* AdjustedPosSp = fPosSp x Ksp_Pos_Active */

	float error = adjusted_SV - Act;

	/* ── REQ-PI-001: PI only, D = 0 ──────────────────────── */
	wave_integral += error * 0.001;

	/* REQ-PI-001: D gain = 0, no derivative action */

	float kp_eff = kp * sqrtf(Frequency_Hz);
	float ki_eff = ki * Frequency_Hz;
	float out = kp_eff * error + ki_eff * wave_integral;

	/* Anti-windup */
	if (out > 10.0f)  { out = 10.0f;  wave_integral -= error * (float)dt; }
	if (out < -10.0f) { out = -10.0f; wave_integral -= error * (float)dt; }

	/* ── Zero-crossing detection ──────────────────────────── */
	static float prev_sv_sign = 0.0f;
	int zero_cross = (prev_sv_sign < ST_ && SV >= ST_);
	//printf("SV=%.3f prev_sign=%.3f zero_cross=%d\n",  SV, prev_sv_sign, zero_cross);
	prev_sv_sign = SV;

	if (zero_cross)
	{
		/* REQ-INDEX-001: update indices once per period near zero-crossing */
		//printf("ZERO CROSS! SV=%.3f peak_pos=%.3f index=%d Ksp=%.4f\n", SV, peak_max, nModificatorIndex_Pos_Pos, get_Ksp_Pos_Pos());
		float pos_peak = peak_max;
		float neg_peak = peak_min;
		//printf("peak=%.3f amp=%.3f error=%.3f delta=%.3f index=%d locked=%d\n", pos_peak, Total_Amp, Total_Amp - pos_peak, calculate_delta(Total_Amp), nModificatorIndex_Pos_Pos, pos_locked);

		update_index_with_lock(&nModificatorIndex_Pos_Pos, pos_peak, Val_UL, &pos_locked, &pos_good_count, &prev_amp_pos, "Pos");
		update_index_with_lock(&nModificatorIndex_Pos_Neg, neg_peak, Val_LL, &neg_locked, &neg_good_count, &prev_amp_neg, "Neg");


		/* REQ-SAFE-001: check gain limits */
		check_gain_limit(nModificatorIndex_Pos_Pos, pos_peak, Val_UL, "Pos_Pos");
		check_gain_limit(nModificatorIndex_Pos_Neg, neg_peak, Val_LL, "Pos_Neg");

		/* REQ-OSC-001: evaluate amplitude growth and phase difference */
		osc_evaluate_amplitude_growth();
		//osc_evaluate_phase_difference(Frequency_Hz);
		osc_determine();

		reset_peak();
	}
	//std::cout<<"SV =" <<SV <<"out ="<<out<<" adjusted_SV = " <<adjusted_SV <<" error = " <<error <<" Ksp = " <<Ksp <<" Act = " <<Act <<"mm kp = "<<kp<<" ki = "<<ki;
	//printf("Total_Amp=%.2f Freq=%.2f peak_pos=%.2f index=%d Ksp=%.4f\n", Total_Amp, Frequency_Hz, peak_max,nModificatorIndex_Pos_Pos, get_Ksp_Pos_Pos());	

	return Voltage_to_raw(out);
}

// ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

// ===== Force Control Variables =====
float wave_integral_lc = 0.0f;
int first_call_lc = 1;
struct timespec prev_ts_lc;
float prev_sv_sign_lc = 0.0f;
float peak_max_lc = -1e9f;
float peak_min_lc =  1e9f;
int nModificatorIndex_LC_Pos = 0;
int nModificatorIndex_LC_Neg = 0;
int lc_pos_locked = 0;
int lc_neg_locked = 0;
int lc_pos_good_count = 0;
int lc_neg_good_count = 0;
float prev_amp_lc_pos = 0.0f;
float prev_amp_lc_neg = 0.0f;

float osc_window_max_lc = -1e9f;
float osc_window_min_lc =  1e9f;
float osc_prev_amplitude_lc = 0.0f;
int   osc_growth_count_lc   = 0;
float prev_sv_for_phase_lc = 0.0f;
float prev_act_for_phase_lc = 0.0f;
float sv_zero_cross_time_lc = 0.0f;
float act_zero_cross_time_lc = 0.0f;
float elapsed_time_lc = 0.0f;

static void update_peak_lc(float value)
{
	if (value > peak_max_lc) peak_max_lc = value;
	if (value < peak_min_lc) peak_min_lc = value;
}

static void reset_peak_lc(void)
{
	peak_max_lc = -1e9f;
	peak_min_lc =  1e9f;
}

static void osc_update_window_lc(float value)
{
	if (value > osc_window_max_lc) osc_window_max_lc = value;
	if (value < osc_window_min_lc) osc_window_min_lc = value;
}

static void osc_evaluate_amplitude_growth_lc(void)
{
	float An = (osc_window_max_lc - osc_window_min_lc) / 2.0f;

	if (osc_prev_amplitude_lc > 0.0f)
	{
		float Rn = (An - osc_prev_amplitude_lc) / osc_prev_amplitude_lc;

		if (Rn >= 0.02f)
		{
			osc_growth_count_lc++;
			if (osc_growth_count_lc >= 10)
			{
				AmplitudeGrowthFlag = 1;
			}
		}
		else
		{
			osc_growth_count_lc = 0;
		}
	}
	osc_prev_amplitude_lc = An;

	osc_window_max_lc = -1e9f;
	osc_window_min_lc =  1e9f;
}

static void osc_determine_lc(void)
{
	if (AmplitudeGrowthFlag || PhaseDifferenceFlag)
		OscillationFlag = 1;
	else
		OscillationFlag = 0;
}

static float get_Ksp_LC_Pos(void)
{
	return KSP_BASE * aKpKiModificator[nModificatorIndex_LC_Pos + 250];
}

static float get_Ksp_LC_Neg(void)
{
	return KSP_BASE * aKpKiModificator[nModificatorIndex_LC_Neg + 250];
}



int16_t LC_PID(float SV){
	if (first_call_lc){
		init_modificator_table();
		first_call_lc = 0;
	}

	if (bTestStopFlag){
		return 0;
	}

	/* Tunable gains — adjust manually */
	float kp = 0.15f;
	float ki = 0.010f;

	float Act = getLoad();   // kN

	/* ── Peak tracking ────────────────────────────────────── */
	update_peak_lc(Act);

	/* ── Oscillation window tracking ──────────────────────── */
	osc_update_window_lc(Act);

	/* ── Phase zero-cross tracking ────────────────────────── */
	elapsed_time_lc += LC_DT;

	if (prev_sv_for_phase_lc  < 0.0f && SV  >= 0.0f)
		sv_zero_cross_time_lc  = elapsed_time_lc;
	if (prev_act_for_phase_lc < 0.0f && Act >= 0.0f)
		act_zero_cross_time_lc = elapsed_time_lc;

	prev_sv_for_phase_lc  = SV;
	prev_act_for_phase_lc = Act;

	/* ── Adjusted setpoint via Ksp ────────────────────────── */
	float Ksp         = (SV >= ST_) ? get_Ksp_LC_Pos() : get_Ksp_LC_Neg();
	float adjusted_SV = ST_ + (SV - ST_) * Ksp;

	float error = adjusted_SV - Act;

	/* ── PI (D = 0) ───────────────────────────────────────── */
	wave_integral_lc += error * LC_DT;

	float kp_eff = kp ;//* sqrtf(Frequency_Hz);
	float ki_eff = ki ;//* Frequency_Hz;

	float out = kp_eff * error + ki_eff * wave_integral_lc;

	/* Anti-windup */
	if (out >  10.0f) { out =  10.0f; wave_integral_lc -= error * LC_DT; }
	if (out < -10.0f) { out = -10.0f; wave_integral_lc -= error * LC_DT; }

	/* ── Zero-crossing detection ──────────────────────────── */
	int zero_cross = (prev_sv_sign_lc < ST_ && SV >= ST_);
	prev_sv_sign_lc = SV;

	if (zero_cross){
		float pos_peak = peak_max_lc;
		float neg_peak = peak_min_lc;

		//printf("\n=== ZERO CROSS ===\n");
		//printf("  POS: peak=%.3f | target=%.3f | index_before=%d | locked=%d | good_count=%d\n", pos_peak, Val_UL, nModificatorIndex_LC_Pos, lc_pos_locked, lc_pos_good_count);

		//printf("  NEG: peak=%.3f | target=%.3f | index_before=%d | locked=%d | good_count=%d\n",neg_peak, Val_LL, nModificatorIndex_LC_Neg, lc_neg_locked, lc_neg_good_count);

		update_index_with_lock(&nModificatorIndex_LC_Pos, pos_peak, Val_UL,&lc_pos_locked, &lc_pos_good_count,&prev_amp_lc_pos, "LC_Pos");
		//update_index_with_lock(&nModificatorIndex_LC_Neg, neg_peak, Val_LL,&lc_neg_locked, &lc_neg_good_count,&prev_amp_lc_neg, "LC_Neg");

		//printf("  POS: index_after=%d | locked=%d | good_count=%d\n",
				//nModificatorIndex_LC_Pos, lc_pos_locked, lc_pos_good_count);
		//printf("  NEG: index_after=%d | locked=%d | good_count=%d\n", nModificatorIndex_LC_Neg, lc_neg_locked, lc_neg_good_count);

		check_gain_limit(nModificatorIndex_LC_Pos, pos_peak, Val_UL, "LC_Pos_Pos");
		//check_gain_limit(nModificatorIndex_LC_Neg, neg_peak, Val_LL, "LC_Pos_Neg");

		//printf("  Ksp_Pos=%.4f | Ksp_Neg=%.4f\n",get_Ksp_LC_Pos(), get_Ksp_LC_Neg());
		//printf("==================\n\n");

		osc_evaluate_amplitude_growth_lc();
		osc_determine_lc();
		reset_peak_lc();
	}
	//printf("Exp:%.3f | Act:%.3f | Err:%.3f | Out:%.3f\n", SV, Act, error, out);
	return Voltage_to_raw(out);
}


float Ceiling_limit(float value)
{
	return roundf(value * 100.0f) / 100.0f;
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
		std::cout<<"Smooth Stop\n";
		SendPosition(PID_Controller(0));
		usleep(1000);
	}
}

void GAIN_TABLE()
{
	UserGainReader userGainLUT;
	std::string file = "/home/erl/Hydrive_testing/Hydrive_Firmware/firmware/code/include/user_gain.csv";
	//std::string file = "/home/erl/Working/Develop/Hydrive_Firmware/firmware/code/include/user_gain.csv";
	std::string section;

	if (feedback_file == "Distance")
	{
		section = "LVDT gain";
		user_gain = LVDT_User_gain;
		//std::cout<<"LVDT_User_gain"<<LVDT_User_gain<<"\n";

	}
	else if (feedback_file == "Force")
	{
		section = "Loadcell gain";
		user_gain = LC_User_gain;
	}
	else
	{
		std::cout << "Invalid feedback type\n";
		return;
	}

	if (!userGainLUT.loadSection(file, section))
	{
		std::cout << "Failed to load section\n";
		return;
	}

	if (!userGainLUT.getValues(user_gain, KP, KI))
	{
		std::cout << "Failed to get gain values\n";
		return;
	}

	//std::cout << "kp = " << KP << ", ki = " << KI << "\n";
}

void gain_update_val()
{


	if (            !lut_kp_pos.loadCSVSection("/home/erl/hydraulic-demo-kit_003/Hydrive_Firmware/firmware/code/include/gains_pos.csv", "kp_pos") ||
			!lut_ki_pos.loadCSVSection("/home/erl/hydraulic-demo-kit_003/Hydrive_Firmware/firmware/code/include/gains_pos.csv", "ki_pos") ||
			!lut_kp_neg.loadCSVSection("/home/erl/hydraulic-demo-kit_003/Hydrive_Firmware/firmware/code/include/gains_neg.csv", "kp_neg") ||
			!lut_ki_neg.loadCSVSection("/home/erl/hydraulic-demo-kit_003/Hydrive_Firmware/firmware/code/include/gains_neg.csv", "ki_neg"))
	{
		return;
	}
	printf("\tGain update from csv\n");
	std::cout<<"amp: "<<Total_Amp<<"freq : "<<Frequency_Hz<<"\n";

	kp_pos = lut_kp_pos.getInterpolatedValue(Total_Amp, Frequency_Hz);
	ki_pos = lut_ki_pos.getInterpolatedValue(Total_Amp, Frequency_Hz);
	kp_neg = lut_kp_neg.getInterpolatedValue(Total_Amp, Frequency_Hz);
	ki_neg = lut_ki_neg.getInterpolatedValue(Total_Amp, Frequency_Hz);

	printf("\tkp_pos = %f\n", kp_pos);
	printf("\tki_pos = %f\n", ki_pos);
	printf("\tkp_neg = %f\n", kp_neg);
	printf("\tki_neg = %f\n", ki_neg);
}

void CS_LOGIC_CONSTANT(int FireCount)
{
	recv_domain();
	float sv = Amp;
	double v_cmd = 0.0f;
	printf("[CS_LOGIC_CONSTANT] feedback_file=%s | sv(Amp)=%.3f | ST_=%.3f | getLoad()=%.3f kN | getLVDTpos()=%.2f mm\n",feedback_file.c_str(), sv, ST_, (float)getLoad(), (float)getLVDTpos());
        if (feedback_file == "Distance")
        {
	   printf("Recieved the SV For Diatance in DIstance\n");
           v_cmd = Position_PI(sv);     
        }
        else if (feedback_file == "Force")
        {
            printf("Recieved the SV For Force FIle  in Force \n");
	    v_cmd = Force_PI(sv);           
        }

	SendPosition(Voltage_to_raw(v_cmd));
	send_domain();

	time_cs = threadAddTimespecByNs(time_cs, 1'000'000);
	clock_gettime(CLOCK_MONOTONIC, &tm_m);

	if ((tm_m.tv_sec - prev_tm_m.tv_sec) > 0)
	{
		clock_gettime(CLOCK_MONOTONIC, &prev_tm_m);
	}

	clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &time_cs, NULL);
}

void CS_LOGIC(int FireCount){

	uint64_t start = get_time_ns();
	recv_domain();
	SendPosition(PID_Controller(CV_Angle[BufferIndex][FireCount]));
	send_domain();
	uint64_t exec = get_time_ns() - start;
	TASK_TIMING_UPDATE(CS_timing, exec, 1'000'000ULL); // 2 ms
	time_cs= threadAddTimespecByNs(time_cs, 1'000'000);
	clock_gettime(CLOCK_MONOTONIC,&tm_m);
	if((tm_m.tv_sec - prev_tm_m.tv_sec) > 0)
	{
		clock_gettime(CLOCK_MONOTONIC,&prev_tm_m);
	}
	//usleep(1000);
	clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &time_cs, NULL);
}

void load_data_to_mqtt_buffer(int mqtt_buf,int no_count,int CyFireCount)
{
	Time[mqtt_buf][no_count] = ((float)time_cs.tv_sec - (start_tm.tv_sec)) + ((float)time_cs.tv_nsec/(1'000'000'000) - (float)start_tm.tv_nsec/(1'000'000'000));

	if (Wave_type == "square" || Wave_type == "constant"){

		float LVDT_ROUNDED = std::round((EMAmovingAverage(((float)getLVDTpos()),0.01)) * 100.0f) / 100.0f;
		float error = Amp - LVDT_ROUNDED;
		// Deadband
		if (fabs(error) < 0.2f)
		{
			printf("Deadband\n");
			LVDT_ROUNDED = Amp;
		}
		Angle[mqtt_buf][no_count] = LVDT_ROUNDED;
	}
	else {
		Angle[mqtt_buf][no_count] = EMAmovingAverage(((float)getLVDTpos()),0.05);
	}
	d_dt.push(CV_Angle[BufferIndex][CyFireCount]);
	Displacement[mqtt_buf][no_count] = d_dt.front();d_dt.pop();
	//Displacement[mqtt_buf][no_count] = CV_Angle[BufferIndex][CyFireCount];

	Force[mqtt_buf][no_count] = getLoad();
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
	//printf("\t gain update\n");
	kp = parameters["kp"];
	ki = parameters["ki"];
	kd = parameters["kd"];
	gain_boost_pos = parameters["gain_boost_pos"];
	gain_boost_neg = parameters["gain_boost_neg"];

	//kp_constant = parameters["kp_constant"];
	//ki_constant = parameters["ki_constant"];

	//printf("kp_cons =%f ki_cons =%f\n",kp_constant,ki_constant);
	//printf("kp=%.3f ki=%.3f kd=%.3f\n", kp, ki, kd);
}


static const int FZ_TABLE[] = {
	1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 12, 13, 14, 15
};

static const int SIZE_TABLE[] = {
	60, 65, 62, 65, 64, 53, 52, 51, 50, 49, 48, 48, 48, 48, 48
};

static constexpr int TABLE_LEN = sizeof(FZ_TABLE) / sizeof(FZ_TABLE[0]);

/* ---------------- Get Queue Size ---------------- */

int getQueueSizeFromFreq(int freq)
{
	for (int i = 0; i < TABLE_LEN; ++i)
	{
		if (freq <= FZ_TABLE[i])
			return SIZE_TABLE[i];
	}
	return SIZE_TABLE[TABLE_LEN - 1]; // fallback
}

/* ---------------- Resize Queue ---------------- */

void updateQueueSize(std::queue<float>& q, int freq)
{
	int newSize = getQueueSizeFromFreq(freq);
	int oldSize = static_cast<int>(q.size());

	if (newSize > oldSize)
	{
		// Increase size → push zeros
		for (int i = 0; i < (newSize - oldSize); ++i)
		{
			q.push(0.0f);
		}
	}
	else if (newSize < oldSize)
	{
		// Decrease size → pop oldest values (FIFO)
		for (int i = 0; i < (oldSize - newSize); ++i)
		{
			q.pop();
		}
	}
}


//void Limit_Checker(int Curr_pos,float min_mm,float max_mm)
/*void Limit_Checker(int Curr_pos, float min_val, float max_val)
{
	if(LIMIT_COUNT < LIMT_COUNTER_DATA)
	{
		std::cout<<"Limit Count::"<<LIMIT_COUNT<<"LIMIT_COUNTER_DATA"<<LIMT_COUNTER_DATA<<"\n";
		printf("[DEBUG] FORCE LIMITER STOP: Current %d >= Threshold %d\n", LIMT_COUNTER_DATA, LIMIT_COUNT);
		LIMT_COUNTER_DATA = 0;
		LIMITER_IP = ON_M;
		std::cout<<" inside EMR_STATE"<<"\n";
		STATE = EMR_STATE;
		push_log("[LIMIT_EXCEEDED] The internal Limiter Counter exceeded the threshold of " + std::to_string(LIMIT_COUNT) + " cycles.");

	}
	std::cout<<"LIMT_COUNTER_DATA"<<LIMT_COUNTER_DATA<<"\n";
	printf("[Limit_Checker] feedback=%s | min=%.3f | max=%.3f | ""PU+=%.3f PU-=%.3f PL+=%.3f PL-=%.3f | ""DIS_PU+=%d DIS_PU-=%d DIS_LU+=%d DIS_LU-=%d | ""count=%d/%d\n",feedback_file.c_str(), min_val, max_val,PU_plus, PU_minus, PL_plus, PL_minus,DIS_PU_PLUS, DIS_PU_MINUS, DIS_LU_PLUS, DIS_LU_MINUS,LIMT_COUNTER_DATA, LIMIT_COUNT);
	//positive upper limit lower limit
#if 0
	if (max_mm < PL_plus || max_mm > PU_plus)
	{
		printf("\tUpper limit \n");
		LIMT_COUNTER_DATA++;
	}
	if (min_mm < PL_minus || min_mm > PU_minus)
	{
		printf("\tLower limit \n");
		LIMT_COUNTER_DATA++;
	}
#endif
	// ── All 4 active → check all 4, still +1 max ─────────────────────────────
	if (DIS_PU_PLUS && DIS_PU_MINUS && DIS_LU_PLUS && DIS_LU_MINUS)
	{
		if (max_val > PU_plus || min_val > PU_minus || max_val < PL_plus || min_val < PL_minus)
		{
			printf("\tAll limits combined exceeded\n");
			LIMT_COUNTER_DATA++;
		}
		return;
	}

	// ── PU pair ───────────────────────────────────────────────────────────────
	if (DIS_PU_PLUS && DIS_PU_MINUS)
	{
		if (max_val > PU_plus || min_val > PU_minus)
		{
			printf("\tPU combined limit exceeded\n");
			LIMT_COUNTER_DATA++;
		}
		// No return — fall through to LU checks
	}
	else
	{
		if (DIS_PU_PLUS && max_val > PU_plus)
		{
			printf("\tPU+ limit exceeded\n");
			LIMT_COUNTER_DATA++;
		}
		else if (DIS_PU_MINUS && min_val > PU_minus)
		{
			printf("\tPU- limit exceeded\n");
			LIMT_COUNTER_DATA++;
		}
	}

	// ── LU pair ───────────────────────────────────────────────────────────────
	if (DIS_LU_PLUS && DIS_LU_MINUS)
	{
		if (max_val < PL_plus || min_val < PL_minus)
		{
			printf("\tLU combined limit exceeded\n");
			LIMT_COUNTER_DATA++;
		}
	}
	else
	{
		if (DIS_LU_PLUS && max_val < PL_plus)
		{
			printf("\tLU+ limit exceeded\n");
			LIMT_COUNTER_DATA++;
		}
		else if (DIS_LU_MINUS && min_val < PL_minus)
		{
			printf("\tLU- limit exceeded\n");
			LIMT_COUNTER_DATA++;
		}
	}


}*/
void Limit_Checker(int Curr_pos, float min_val, float max_val)
{
    // ── EMR Trigger Check ─────────────────────────────────────────────────────
    if(LIMT_COUNTER_DATA >= LIMIT_COUNT)
    {
        std::cout << "Limit Count::" << LIMIT_COUNT << " LIMIT_COUNTER_DATA" << LIMT_COUNTER_DATA << "\n";
        printf("[DEBUG] LIMITER STOP: Counter %d reached Threshold %d\n", LIMT_COUNTER_DATA, LIMIT_COUNT);
        LIMT_COUNTER_DATA = 0;
        LIMITER_IP = ON_M;
        std::cout << " inside EMR_STATE" << "\n";
        STATE = EMR_STATE;
        push_log("[LIMIT_EXCEEDED] The internal Limiter Counter exceeded the threshold of " + std::to_string(LIMIT_COUNT) + " cycles.");
        return;
    }
    LIMITER_IP = OFF_M;
    printf("[Limit_Checker] feedback=%s | min=%.3f | max=%.3f | "
           "PU+=%.3f PU-=%.3f PL+=%.3f PL-=%.3f | "
           "count=%d/%d\n",
           feedback_file.c_str(), min_val, max_val,
           PU_plus, PU_minus, PL_plus, PL_minus,
           LIMT_COUNTER_DATA, LIMIT_COUNT);

    // ── Select correct flags based on feedback mode ───────────────────────────
    bool PU_P, PU_M, LU_P, LU_M;

    if (feedback_file == "Force")
    {
        PU_P = FOR_PU_PLUS;
        PU_M = FOR_PU_MINUS;
        LU_P = FOR_LU_PLUS;
        LU_M = FOR_LU_MINUS;
    }
    else  // Distance
    {
        PU_P = DIS_PU_PLUS;
        PU_M = DIS_PU_MINUS;
        LU_P = DIS_LU_PLUS;
        LU_M = DIS_LU_MINUS;
    }

    // ── All 4 active → check all 4, +1 max per cycle ─────────────────────────
    if (PU_P && PU_M && LU_P && LU_M)
    {
        if (max_val > PU_plus || min_val < PU_minus || max_val < PL_plus || min_val > PL_minus)
        {
            printf("\tAll limits combined exceeded\n");
            LIMT_COUNTER_DATA++;
        }
        return;
    }

    // ── PU pair ───────────────────────────────────────────────────────────────
    if (PU_P && PU_M)
    {
        if (max_val > PU_plus || min_val < PU_minus)
        {
            printf("\tPU combined limit exceeded\n");
            LIMT_COUNTER_DATA++;
        }
        // No return — fall through to LU checks
    }
    else
    {
        if (PU_P && max_val > PU_plus)
        {
            printf("\tPU+ limit exceeded | max_val=%.3f > PU_plus=%.3f\n", max_val, PU_plus);
            LIMT_COUNTER_DATA++;
        }
        else if (PU_M && min_val < PU_minus)
        {
            printf("\tPU- limit exceeded | min_val=%.3f < PU_minus=%.3f\n", min_val, PU_minus);
            LIMT_COUNTER_DATA++;
        }
    }

    // ── LU pair ───────────────────────────────────────────────────────────────
    if (LU_P && LU_M)
    {
        if (max_val < PL_plus || min_val > PL_minus)
        {
            printf("\tLU combined limit exceeded\n");
            LIMT_COUNTER_DATA++;
        }
    }
    else
    {
        if (LU_P && max_val < PL_plus)
        {
            printf("\tLU+ limit exceeded | max_val=%.3f < PL_plus=%.3f\n", max_val, PL_plus);
            LIMT_COUNTER_DATA++;
        }
        else if (LU_M && min_val > PL_minus)
        {
            printf("\tLU- limit exceeded | min_val=%.3f > PL_minus=%.3f\n", min_val, PL_minus);
            LIMT_COUNTER_DATA++;
        }
    }

    std::cout << "LIMT_COUNTER_DATA after check: " << LIMT_COUNTER_DATA << "\n";
}

/*void SAFETY_CHECK(float actual_mm)
{
	//if((actual_mm < -11.5f) || (actual_mm > 11.5f))
	if((actual_mm < -48.0f) || (actual_mm > 48.f))
	{
		//ENTER_EMR();
		//Position_PI(0);
		std::cout<<"\tactual_mm"<<actual_mm<<"\n";
		STATE = EMR_STATE;
	}
}
void FORCE_SAFETY_CHECK(float actual_kn)
{
	if(actual_kn >= 14.25f || actual_kn <= -14.25f)
	{
		std::cout<<"\tForce Exceeds above 4.5 is danger  (4.5 KN)! actual_kn = "<<actual_kn<<"\n";
		Alarm_code = FOR002;
		STATE = EMR_STATE;
	}
}*/
bool SENSOR_SAFETY_CHECK(float SV)
{
    // ── Read both sensors every call ─────────────────────────────────────────
    float lvdt = getLVDTpos();    // physical position — always mm
    float load = getLoad();       // load cell reading — always kN

    // ── Static state ─────────────────────────────────────────────────────────
    static float   prev_lvdt           = 0.0f;
    static float   prev_load           = 0.0f;
    static int     runaway_counter     = 0;
    static float   min_lvdt_window     = 0.0f;
    static float   max_lvdt_window     = 0.0f;
    static float   min_sv_window       = 0.0f;
    static float   max_sv_window       = 0.0f;
    static int     window_timer        = 0;
    static int     test_active_counter = 0;
    static STATE_t prev_tracked_state  = IDLE_STATE;
    static bool    first_run_check     = true;

    // =========================================================================
    //  0. GRACE PERIOD
    //     Reset all state when test transitions into RUNNING fresh.
    //     Prevents stale counters/windows from a previous test firing
    //     immediately at the start of the next one.
    // =========================================================================
    if (STATE == RUNNING_STATE && prev_tracked_state != RUNNING_STATE)
    {
        test_active_counter = 0;
        runaway_counter     = 0;
        window_timer        = 0;
        min_lvdt_window     = lvdt;
        max_lvdt_window     = lvdt;
        min_sv_window       = SV;
        max_sv_window       = SV;
        first_run_check     = true;
    }
    prev_tracked_state = STATE;

    if (STATE == RUNNING_STATE)
        test_active_counter++;

    // Exact sample count for one full wave cycle
    int loops_for_one_cycle = 1000;
    if (Frequency_Hz > 0.01f)
        loops_for_one_cycle = (int)(1000.0f / Frequency_Hz);

    // ── Seed history on the very first sample, skip all checks this tick ──────
    if (first_run_check)
    {
        first_run_check = false;
        prev_lvdt = lvdt;
        prev_load = load;
        return true;
    }

    // =========================================================================
    //  1. LVDT HARD LIMIT — NEVER BYPASSED, active in BOTH modes
    //
    //  Even in Force mode the actuator must not over-travel physically.
    //  Triggers EMR immediately, no counter needed.
    // =========================================================================
    if ((lvdt < -45.0f) || (lvdt > 45.0f))
    {
        printf("[EMR] LVDT HARD LIMIT: %.2f mm exceeds ±45.0 mm\n", lvdt);
        Alarm_code = POS002;
        ProcessAlarm();
        STATE = EMR_STATE;
        return false;
    }

    // =========================================================================
    //  2. FORCE HARD LIMIT — NEVER BYPASSED, active in BOTH modes
    //
    //  Even in Distance mode the specimen can overload before the position
    //  limit is reached. Triggers EMR immediately, no counter needed.
    // =========================================================================
    if ((load >= 10.0f) || (load <= -10.0f))
    {
        printf("[EMR] FORCE HARD LIMIT: %.3f kN exceeds ±10.0 kN\n", load);
        Alarm_code = FOR002;
        ProcessAlarm();
        STATE = EMR_STATE;
        return false;
    }

    // =========================================================================
    //  3. DIRECTIONAL RUNAWAY RAMP — NEVER BYPASSED
    // =========================================================================
    {
        float feedback        = (feedback_file == "Force") ? load : lvdt;
        float error           = SV - feedback;
        float error_magnitude = std::fabs(error);
        float lvdt_velocity   = lvdt - prev_lvdt;   // mm per sample

        if (error_magnitude > 5.0f)
        {
            bool diverging = (error > 0.0f && lvdt_velocity < -0.005f) ||
                             (error < 0.0f && lvdt_velocity >  0.005f);

            if (diverging)
            {
                runaway_counter++;
                if (runaway_counter > 300)
                {
                    printf("[EMR] DIRECTIONAL RUNAWAY: error=%.2f | LVDT velocity=%.4f mm/sample\n",error, lvdt_velocity);
                    Alarm_code = POS004;
                    ProcessAlarm();
                    STATE = EMR_STATE;
                    return false;
                }
            }
            else
            {
                runaway_counter = 0;
            }
        }
        else
        {
            runaway_counter = 0;
        }
    }

    // =========================================================================
    //  4. STUCK ACTUATOR — Exact 1-cycle window analysis
    // =========================================================================
    if (Wave_type != "constant")
    {
        window_timer++;

        if (lvdt < min_lvdt_window) min_lvdt_window = lvdt;
        if (lvdt > max_lvdt_window) max_lvdt_window = lvdt;
        if (SV   < min_sv_window)   min_sv_window   = SV;
        if (SV   > max_sv_window)   max_sv_window   = SV;

        if (window_timer >= loops_for_one_cycle)
        {
            float lvdt_travel = max_lvdt_window - min_lvdt_window;   // mm
            float sv_travel   = max_sv_window   - min_sv_window;     // mm or kN

            if (sv_travel > 2.0f && lvdt_travel < 0.5f)
            {
                printf("[EMR] ACTUATOR STUCK: SV travel=%.2f | LVDT travel=%.2f mm\n",
                       sv_travel, lvdt_travel);
                Alarm_code = POS003;
                ProcessAlarm();
                STATE = EMR_STATE;
                return false;
            }

            // Reset window for next cycle
            window_timer    = 0;
            min_lvdt_window = lvdt;
            max_lvdt_window = lvdt;
            min_sv_window   = SV;
            max_sv_window   = SV;
        }
    }

    // ── Update history for next sample ────────────────────────────────────────
    prev_lvdt = lvdt;
    prev_load = load;
    return true;
}
// ---------------- HELPER: ARRAY TO STRING ----------------
std::string array_to_string(float arr[][SIZE], int mqtt_buf)
{
	std::ostringstream oss;
	for (int i = 0; i < SIZE; i++)
	{
		oss << arr[mqtt_buf][i];
		if (i != SIZE - 1)
			oss << ",";
	}
	return oss.str();
}

// ---------------- BUILD JSON ----------------
std::string build_json(int mqtt_buf)
{
	std::string string_time = array_to_string(StTime, mqtt_buf);
	std::string SV         = array_to_string(StAngle, mqtt_buf);
	std::string Torque     = array_to_string(StDisplacement, mqtt_buf);

	std::string str_pub = "{"
		"\"time\":[" + string_time + "],"
		"\"wave_1\":[" + SV + "],"
		"\"wave_2\":[" + Torque + "],"
		"\"wave_3\":[" + SV + "]"
		"}";

	return str_pub;
}

// ---------------- MQTT PUBLISH ----------------
void publish_mqtt(const std::string &json)
{
	std::string cmd = "mosquitto_pub -t \"wave/data\" -m \"";

	// Escape quotes
	for (char c : json)
	{
		if (c == '"')
			cmd += "\\\"";
		else
			cmd += c;
	}

	cmd += "\"";

	//std::cout << "CMD:\n" << cmd << "\n\n";

	exec(cmd.c_str());
}

// ---------------- YOUR DATA FUNCTION ----------------
void load_data_to_mqtt_buffer_st(int mqtt_buf, int no_count)
{
	// Dummy data (replace with your real signals)
	clock_gettime(CLOCK_MONOTONIC,&time_cs);
	StTime[mqtt_buf][no_count] = ((float)time_cs.tv_sec - (start_tm.tv_sec)) + ((float)time_cs.tv_nsec/(1'000'000'000) - (float)start_tm.tv_nsec/(1'000'000'000));

	float LVDT_ROUNDED = std::round(EMAmovingAverage(((float)getLVDTpos()),0.01) * 100.0f) / 100.0f;

	float Amp = 5.0f;
	float error = Amp - LVDT_ROUNDED;

	// Deadband
	if (fabs(error) < 0.2f)
	{
		LVDT_ROUNDED = Amp;
	}

	StAngle[mqtt_buf][no_count] = LVDT_ROUNDED;
	d_dt.push(0);
	StDisplacement[mqtt_buf][no_count] = d_dt.front();d_dt.pop();
	//std::cout << "Sample[" << no_count << "] = " << LVDT_ROUNDED << "\n";
}

void REAL_Mode_Run(){
	//Runs only when the system in Run mode
	clock_gettime(CLOCK_MONOTONIC,&prev_tm_m);
	clock_gettime(CLOCK_MONOTONIC,&start_tm);
	total_error = 0;
	prev_error = 0;
	LIMT_COUNTER_DATA = 0;

	if(STATE == BIAS_STATE)
	{
		Position_PI(idle_st);
		printf("BIAS STATE\n");
		/*
		   for(int temp=1;temp<=1000;temp++)
		   {
		//			std::cout<<CS_Interpolation(temp,1,100,0,CV_Angle[BufferIndex][0])*327.6f<<"\n";
		//SendPosition(PID_Controller(ST_));
		//usleep(1000);
		}
		*/
		STATE = RUNNING_STATE;
	}

	if (STATE == IDLE_STATE){
		//printf("Expected ::%f|| Output::%f || Actual ::%f \n",SV ,(0.85*error)*3276.7f,(EMAmovingAverage(((float)getLVDTpos()),0.0001) - ERROR_DISTANCE));
		//printf("LVDT_VALUE ::%f \n",(EMAmovingAverage(((float)getLVDTpos()),0.01) - ERROR_DISTANCE));
		//kp = -0.25,


		idle_st   = GUIConnect_obj.GetST_FromJson();
		RUN_COUNTER_DATA = 0;
		//std::cout<<"ST_"<<idle_st<<"\n";

		//std::cout<<"ST_"<<ST_<<"\n";
		if (Motor == ON_M && Pressure == ON_M && STATE == IDLE_STATE)
		{
			recv_domain();
			gain_update();
			//SetIDLEHoming(LVDT_PID(0));
			double v_cmd = Position_PI(idle_st);
			SetIDLEHoming(Voltage_to_raw(v_cmd));
			send_domain();
		}else{	
			if(LVDT_ZERO)
			{
				printf("LVDT Homing\n");
				LVDT_Zero_Set();
				LVDT_ZERO = false;
			}
		}
		//reset the waveform peak values :
		reset_ksp_state();

		first_call = 1;
	}

	if(STATE == RUNNING_STATE )
	{
		int mqtt_buf = 0;
		//std::cout<<"OUT OF FIRING COUNT------------------------------------------------------\n";
		clock_gettime(CLOCK_MONOTONIC,&time_cs);
		IDLE_pop_fill();
		gain_update();
		first_call = 1;


		//Get gain from user input :
		GAIN_TABLE();

		while(!CycleCompleted)
		{
			//sending = true;
			int no_count = 0;
			int CyFireCount = 1;
			struct timespec start_tm,end_tm;
			clock_gettime(CLOCK_MONOTONIC,&start_tm);

			if(Wave_type != "constant"){
				//kp = getValue(Total_Amp , Frequency_Hz);
				//std::cout<<"\tkp ="<<kp<<"\n";
				updateQueueSize(d_dt, Frequency_Hz);
				/*float prev_mm = 0.0f;
				float min_mm  = 0.0f;
				float max_mm  = 0.0f;
				bool  first_sample = true;*/
				float prev_mm  = 0.0f;
				float min_mm   = 0.0f;
				float max_mm   = 0.0f;
				float prev_kn  = 0.0f;
				float min_kn   = 0.0f;
				float max_kn   = 0.0f;
				bool  first_sample = true;

				while(CyFireCount < CycleDuration[BufferIndex])
				{
					if(CyFireCount < (CycleDuration[BufferIndex] - 1))	//printf("Ending the Cycle loop now\n");
					if (STATE == EMR_STATE) 	break;
					idle_st = ST_;
					CS_LOGIC(CyFireCount);
					float sv = CV_Angle[BufferIndex][CyFireCount];
			                if (!SENSOR_SAFETY_CHECK(sv))
					 {
     						   STATE = EMR_STATE;
        					   break;
   				         }
					if (STATE == EMR_STATE) break;
					if (feedback_file == "Distance")
					{
						float actual_mm = ((float)getLVDT()/3275.0f) * 5.0f;
						if (fabsf(actual_mm - sv) > 5.0f)
						{ 
							//Alarm_code = POS004;
							ProcessAlarm();
							//RaiseAlarm("POS004");
						}
					}
					else if (feedback_file == "Force")
					{
						//float actual_force = ((float)getLoad()/3275.0f) * 10.0f;
						float actual_force =((float)getLoad());
						//printf(" Actual Force is = %f \n",actual_force);
						if (fabsf(actual_force - sv) > 40.0f)
						{ 
							//Alarm_code = POS004;
							ProcessAlarm();//	 RaiseAlarm("FOR004");
						}
					}
					float actual_mm = (float)getLVDTpos();
					SENSOR_SAFETY_CHECK(sv);

					/* ---- First sample initialization ---- */
					if (first_sample)
					{
						/*min_mm = actual_mm;
						max_mm = actual_mm;
						prev_mm = actual_mm;
						first_sample = false;*/
						min_mm      = actual_mm;
   					        max_mm      = actual_mm;
                                                prev_mm     = actual_mm;
    						float actual_kn = getLoad();
   						min_kn      = actual_kn;
    						max_kn      = actual_kn;
    						prev_kn     = actual_kn;
    						first_sample = false;
					}

					else
					{
						if (actual_mm < prev_mm)
						{
							if (actual_mm < min_mm)		min_mm = actual_mm;
						}
						else if (actual_mm > prev_mm)
						{
							if (actual_mm > max_mm)		max_mm = actual_mm;
						}
						prev_mm = actual_mm;
						 // Force peaks
    						float actual_kn = getLoad();
    						if (actual_kn < prev_kn)
    						{
        					if (actual_kn < min_kn)  min_kn = actual_kn;
    						}
    						else if (actual_kn > prev_kn)
    						{
        					if (actual_kn > max_kn)  max_kn = actual_kn;
    						}
    						prev_kn = actual_kn;
					}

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

				if(STATE != RUNNING_STATE){
					static float prev_pos_stop = 0.0f;
					int temp_iter = 0,mqtt_buf=0;
					printf("CyFireCount :: %d ||Complete Duration :: %d \n",CyFireCount, CycleDuration[BufferIndex]);

					while (STATE != RUNNING_STATE)
					{
						clock_gettime(CLOCK_MONOTONIC,&time_cs);
						//printf("Inside cycle strop state\n");
						if(temp_iter%10 == 9)
						{
							std::string json = build_json(mqtt_buf);
							publish_mqtt(json);
							//temp_iter = 0;
						}

						load_data_to_mqtt_buffer_st(mqtt_buf, temp_iter%10);
						float curr_pos = (float)getLVDTpos();

						if (STATE == EMR_STATE) 	break;
						if(temp_iter >= 100)		break;
						if (prev_pos_stop < ST_ && curr_pos >= ST_)
						{
							printf("ST_ Reached = %.3f, stopping test\n", ST_);
							break;
						}
						prev_pos_stop = curr_pos;
						temp_iter++;
						usleep(1000);
					}

					prev_pos_stop = 0.0f;
				}	


				if(STATE != RUNNING_STATE)	break;
				clock_gettime(CLOCK_MONOTONIC,&end_tm);
				//check_states();
				//if(LIMITER_MODE)	Limit_Checker(CyFireCount,min_mm,max_mm);
				if (LIMITER_MODE)
				{
    				 if (feedback_file == "Force")
                                 Limit_Checker(CyFireCount, min_kn, max_kn);
                                 else
                                  Limit_Checker(CyFireCount, min_mm, max_mm);
                                 }
				// Get gain from user input :
#ifdef DYNAMIC_GAIN
				if((((Total_Amp + ST_) - max_mm) > 0.5) || (((Total_Amp*(-1) + ST_) - min_mm) > 0.5)) 
				{
					//Additional of few gain values
					//Pos Kp Addition is :: ((Total_Amp + ST_) - max_mm)/10
					//Neg Kp Addition is :: ((Total_Amp*(-1) + ST_) - min_mm)/10
					//std::cout<< "pos Kp is ::"<< (Frequency_Hz/10 + ((Total_Amp + ST_) - max_mm)/10)<<"Neg Kp is ::"<< (Frequency_Hz/10 + ((Total_Amp*(-1) + ST_) - min_mm)/10)<<"\n";
				}

#endif
				GAIN_TABLE();
				gain_update();
			}
			else {
				//printf("Peak reset\n");
				float sv = Amp;
				while (CyFireCount < CycleDuration[BufferIndex])
				{

					if(STATE != RUNNING_STATE)	break;
					
					if (!SENSOR_SAFETY_CHECK(sv))
					{
						STATE = EMR_STATE;
						//ProcessAlarm();
						break;   // EXIT LOOP
					}
					

					CS_LOGIC_CONSTANT(sv);
					if(LVDT_ZERO)
					{
						printf("LVDT Homing\n");
						LVDT_Zero_Set();
						LVDT_ZERO = false;
					}

					float actual_mm = (float)getLVDTpos();
					if (!SENSOR_SAFETY_CHECK(sv))     // then check
					{
    						STATE = EMR_STATE;
    						break;
					}
					if (STATE == EMR_STATE) break;
					if (CyFireCount % 10 == 0 && CyFireCount != 0)
					{
						load_data_to_mqtt_buffer(mqtt_buf, no_count, CyFireCount);
						_mqtt.recv_values(mqtt_buf, 10);
						mqtt_buf ^= 1;
						no_count = 0;
					}
					else
					{
						load_data_to_mqtt_buffer(mqtt_buf, no_count, CyFireCount);
						no_count++;
					}

					CyFireCount++;
				}
			}


			if(no_count != 0)
			{
				_mqtt.recv_values( mqtt_buf,no_count);
			}
			//LIMT_COUNTER_DATA++;
			(mqtt_buf == 0)? mqtt_buf = 1:mqtt_buf = 0;
			//std::cout<<"OUT OF FIRING COUNT------------------------------------------------------\n";

			if(COUNTER_START && !COUNTER_RUNNING)
			{
				COUNTER_RUNNING   = true;
				COUNTER_START	  = false;
				//RUN_COUNTER_DATA  = 0;
			}
			if(COUNTER_RUNNING)
			{
				RUN_COUNTER_DATA++;
				std::cout<<"\tRUN_COUNTER_DATA"<<RUN_COUNTER_DATA<<"/n";
				if(RUN_COUNTER_DATA == FINAL_COUNT_DATA || STATE == STOP_STATE )
				{
					std::cout<<"\tRUN_COUNTER_DATA"<<RUN_COUNTER_DATA<<"/n";
					COUNTER_RUNNING	= false;
					PV_Status	= 1;
				}
				else PV_Status	= 0;
			}

			if(UpdatedBuffindex)
			{
				printf("updated JSON buffindex\n");
				(BufferIndex == 0)?BufferIndex = 1:BufferIndex = 0;
				UpdatedBuffindex = false;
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

//This is a thread
void CS_RUN_MAIN(){
	switch(RUNNING_MODE){
		case PLANT_MODEL:
			REAL_Mode_Run();
			break;
		case LVDT_MODE:
			REAL_Mode_Run();
			break;
		default:
			break;
	}

}
