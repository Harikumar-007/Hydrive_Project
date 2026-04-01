
// Include Files here
#include<stdio.h>
#include<iostream>
#include <stdint.h>
#include <vector>
#include "../code/global.h"
#ifndef _GUICONNECT_
#define _GUICONNECT_


extern std::vector<float> CV_Angle_SP;


typedef struct 
{
	uint16_t subCycleGId[100];
	uint16_t subCycleMax;
	uint16_t subCycleRepatCount[100];
}structWavePattern;

typedef struct 
{
	uint16_t wPatternId[100];
	uint16_t wPatternMax;
	uint16_t wPatternRepeatCount[100];
	structWavePattern wavePatternSC[100];
}structMasterCycle;


extern int CycleRepeatCount[2];
extern int CycleDuration[2];
extern structMasterCycle masterCycle;


class GUIConnect
{

	private: 
		uint64_t cycleCount;
		uint64_t cycleParseCount;
		int GUIStart;

	public:
		GUIConnect();
		~GUIConnect();
		int ParseJsonUpdateBuffer(int bufIndex, uint8_t SubCycleID,std::vector<float> *CV_Angle_v);
		int ParseMasterCycle();
		int ParseSignals(int patternMaxCount);
		int ReadLimitJSON();
		float GetST_FromJson();
};
#endif
