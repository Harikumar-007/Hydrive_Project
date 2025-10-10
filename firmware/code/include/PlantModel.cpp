#include "../global.h"
#include "../global_02.h"
#include "EthercatManager.h"

#include <stdio.h>
#include <math.h>

int i=0;
/**
 * Things to do
 * 1)Receive Actuator data in ch01
 * 2)Process the actuator data which is recived in ch01
 * 3)Give the data to LVDT and Load-Cell block
 * 4)send the LVDT and Load-Cell block data to ch02 and cho3 of A/I
 *
 */


// ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~


/*
===============================================================================
 Variable Descriptions (with Units)
===============================================================================

  Time Control:
  ----------------------------------------------------------------------------
  float dt               → [s]   Time step for integration (simulation interval)
  float sim_time         → [s]   Total Time duration

  Input Signal:
  ----------------------------------------------------------------------------
  float current_input    → [mA]  Input current to simulate control signal (±20 mA range)

  Lookup Tables:
  ----------------------------------------------------------------------------
  float current_table[]        → [mA]   Input current values for pressure lookup
  float pressure_table[]       → [bar]  Output pressure difference across spool valve

  float spool_pos_table[]      → [mm]   Spool position values for actuator pressure lookup
  float chamber_pressure_table[] → [bar] Output pressure difference to actuator piston chambers

  Spool Dynamics:
  ----------------------------------------------------------------------------
  float spool_mass       → [kg]        Mass of spool
  float spool_damping    → [N·s/m]     Viscous damping coefficient
  float spool_stiffness  → [N/m]       Spring stiffness of spool centering spring
  float spool_max        → [mm]        Maximum allowed spool displacement

  float spool_pos        → [mm]        Current spool displacement (state)
  float spool_vel        → [mm/s]      Current spool velocity

  Actuator (Piston) Dynamics:
  ----------------------------------------------------------------------------
  float piston_mass      → [kg]        Mass of the actuator piston
  float piston_damping   → [N·s/m]     Viscous damping of actuator
  float piston_stiffness → [N/m]       Stiffness (e.g., preload force or spring return)
  float piston_max       → [mm]        Maximum allowed piston stroke

  float piston_pos       → [mm]        Current piston displacement (state)
  float piston_vel       → [mm/s]      Current piston velocity

==============================================================================
*/


// =================== Constants ===================

float dt = 0.001f;
float sim_time = 2.0f;

// Spool Parameters
float spool_mass = 0.05f;
float spool_damping = 10.0f;
float spool_stiffness = 500.0f;
float spool_max = 0.005f;

// Piston Parameters
float piston_mass 	= 6.0f;		//5.0f;
float piston_damping 	= 90.0f;	//100.0f;
float piston_stiffness 	= 70.0f;	//5.0f;
float piston_max 	= 0.05f;

// Lookup Table (Current → Pressure)
#define CURR_SIZE 5
float current_table[CURR_SIZE]    = {-20, -10, 0, 10, 20};     // in mA
float pressure_table[CURR_SIZE]   = {-200, -40, 0, 40, 200};   // in bar

// Lookup Table (Spool Pos → Pressure)
#define SPOOL_SIZE 5
float spool_pos_table[SPOOL_SIZE]   = {-1.0, -0.5, 0, 0.5, 1.0};   // mm
float chamber_pressure_table[SPOOL_SIZE] = {-80, -40, 0, 40, 80};  // bar


// =================== State Variables ===================

float spool_pos = 0.0f, spool_vel = 0.0f;
float piston_pos = 0.0f, piston_vel = 0.0f;

// =================== Interpolation Function ===================

float linear_interp(float x, float *x_table, float *y_table, int size) {
    for (int i = 0; i < size - 1; i++) {
        if (x >= x_table[i] && x <= x_table[i + 1]) {
            float x0 = x_table[i];
            float x1 = x_table[i + 1];
            float y0 = y_table[i];
            float y1 = y_table[i + 1];
            float slope = (y1 - y0) / (x1 - x0);
            return y0 + slope * (x - x0);
        }
    }
    // Out of bounds → clamp
    if (x < x_table[0]) return y_table[0];
    else return y_table[size - 1];
}

// =================== Dynamics ===================

void spool_dynamics(float pressure_diff) {
    float force = 4908;
    float acceleration = (force - spool_damping * spool_vel - spool_stiffness * spool_pos) / spool_mass;
    spool_vel += acceleration * dt;
    spool_pos += spool_vel * dt;
    if (spool_pos > spool_max) spool_pos = spool_max;
    if (spool_pos < -spool_max) spool_pos = -spool_max;

    //printf("Spool Displacement ::%f\n",spool_pos);
}
int pressure = 2;
void Actuator_dynamics(float force) {
    float acceleration = (force - piston_damping * piston_vel - piston_stiffness * piston_pos) / piston_mass;
    piston_vel += acceleration * dt;
    piston_pos += piston_vel * dt;
    if (piston_pos > piston_max) piston_pos = piston_max;
    if (piston_pos < -piston_max) piston_pos = -piston_max;
    if(piston_pos < 0.0500){
	    //printf("iter ::%d piston_pos Displacement ::%f\n",i,piston_pos);
	    i++;
	    if(i%3==0){
		    //printf("Pressure %d\n",pressure);
		    pressure = 0;
	    }
    }
}



// ~~~~~~~~~~~~~~~~~~~~~END~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~


float ConvertionBlock01(int16_t actuator_val)
{
	return (actuator_val/32767.0f)*20.0f;
	//return ((2)*((float)((uint16_t)actuator_val*(20/32727))));
}

int ConvertionBlock02()
{

}

int ConvertionBlock03()
{

}

float ActuatorBlock(float input_current)
{
	return 0;
}

float LoadBlock(float force)
{
	return (force*3276.7f)/10.0f;
}

float LVDTBlock(float piston_pos)
{
	return (piston_pos*3276.7f)/5.0f;
}

void Plant_model()
{
	i=0;
	while(RUNNING_MODE == PLANT_MODEL && STATE == RUNNING_STATE)
	{
		/*
		   To provide an sine wave current input

		   for (float t = 0; t <= sim_time; t += dt) {
		   float current_input = 20.0f * sinf(2 * 3.14159f * 10.0f * t); // ±15mA sine at 0.5Hz
		   }
		   */

		float input_current = ConvertionBlock01(getPlantActuator());
		//std::cout<<"Input current ::"<<(float)input_current<<"\n" ;

		// 1. Lookup current → pressure diff ΔP1
		float pressure_diff_spool = (linear_interp(input_current, current_table, pressure_table, CURR_SIZE))*1e5f ;

		// 2. Spool dynamics
	    	spool_dynamics(pressure_diff_spool);

    		// 3. Lookup spool position → actuator chamber pressure ΔP2
    		//float pressure_diff_piston = (linear_interp(input_current, current_table, pressure_table, CURR_SIZE))*1e5f ;
    		float pressure_diff_piston = (linear_interp(input_current, current_table, pressure_table, CURR_SIZE))*1e5f ;

	    	// 4. Pressure × Area → Force ( Dia = 25mm -> 4.9087e-4 m2)
	    	// 4. Pressure × Area → Force ( area = 49.48cm2 -> 0.004948 m2)
		
    		float force = pressure_diff_piston *  4.9087e-4; // in N
    		// 5. Actuator piston movement
    		Actuator_dynamics(force);

	    	// 6. Sensor outputs
    		
		UpdatePlantLVDT(LVDTBlock(piston_pos*1000));

    		//force = pressure_diff_piston *  0.005; // in N
		//std::cout<<"Pressure::"<<pressure_diff_piston<<"||Force ::"<<force<<"\n";
		UpdatePlantLoad(LoadBlock(force * 0.01));
		//std::cout<<"Input current is ::"<<(float)(input_current)<<" Displacement is ::"<<LVDTBlock(piston_pos)<<"\n" ;
		//std::cout<<"Recived Angle is ::"<<((float)getPlantActuator()/32767)*10<<"Converted voltage is ::"<<((float)getPlantActuator()/32767)*10<<"\n";
		//std::cout <<"The volatge recv is ::"<<getPlantActuator()<<"\n";
		usleep(1000);	
	}
}

