#include "rapidjson/document.h" 
#include "rapidjson/filereadstream.h" 
#include "RapidJsonParser.h"   
#include <cstdio> 
#include <iostream> 

structMasterCycle masterCycle;

int CycleRepeatCount[2];
int CycleDuration[2];

std::vector<float> CV_Angle_SP;


GUIConnect::GUIConnect()
{ 
	cycleParseCount =0;
}

GUIConnect::~GUIConnect()
{


}

int GUIConnect::ParseMasterCycle()
{
	// Open the file 
	int PatternMax = 0;
	printf("ParseMasterCycle");
	std::string fileName = "/opt/yata_neri/Master/MasterCycle.json";

	printf("FileName:%s\n",fileName.c_str());
	FILE* fp = fopen(fileName.c_str(),"rb");

	if (!fp) { 
		std::cerr << "Error: unable to open file"
			<< std::endl; 
		return 1; 
	} 

	char readBuffer[65536]; 
	rapidjson::FileReadStream is(fp, readBuffer, sizeof(readBuffer)); 

	rapidjson::Document doc; 
	doc.ParseStream(is); 

	if (doc.HasParseError()) { 
		std::cerr << "Error: failed to parse JSON document"<< std::endl; 
		fclose(fp); 
		return 1; 
	} 

	fclose(fp); 

	if (doc.HasMember("SignalMax") && doc["SignalMax"].IsInt()) 
	{ 
		PatternMax = doc["SignalMax"].GetInt(); 
	} 

	if (doc.HasMember("SignalID") && doc["SignalID"].IsArray()) 
	{
		const rapidjson::Value& SignalIDValue = doc["SignalID"];
		std::cout << "SignalID ::[";
		for (rapidjson::SizeType i = 0; i < SignalIDValue.Size(); i++) 
		{ 
			if (SignalIDValue[i].IsInt()) 
			{ 
				masterCycle.wPatternId[i] = SignalIDValue[i].GetInt(); 
				std::cout << masterCycle.wPatternId[i] << " "; 
			} 
		} 
		std::cout << "]\n";
	} 
	if (doc.HasMember("SignalRepeatCount") && doc["SignalRepeatCount"].IsArray()) 
	{ 
		const rapidjson::Value& SignalRepeatCountValue = doc["SignalRepeatCount"];
		std::cout << "SignalRepeatCount ::[";
		for (rapidjson::SizeType i = 0; i < SignalRepeatCountValue.Size(); i++) 
		{ 
			if (SignalRepeatCountValue[i].IsInt()) 
			{ 
				masterCycle.wPatternRepeatCount[i] = SignalRepeatCountValue[i].GetInt();
				std::cout << masterCycle.wPatternId[i] << " "; 
			} 
		} 
		std::cout << "]\n";
	} 
	return PatternMax; 
}

int GUIConnect::ParseSignals(int patternMaxCount)
{

	// Open the file 
	int patternID;
	for(patternID=0;patternID < patternMaxCount ; patternID++)
	{	
		std::string fileName = "/opt/yata_neri/Signals/Signal"+ std::to_string(masterCycle.wPatternId[patternID]) +".json";

		printf("FileName[%s]\n",fileName.c_str());   
		FILE* fp = fopen(fileName.c_str(),"rb");

		if (!fp) { 
			printf("Error: unable to open file\n");
			std::cerr << "Error: unable to open file" << fileName 
				<< std::endl; 
			return 1; 
		} 

		// Read the file into a buffer 
		char readBuffer[65536]; 
		rapidjson::FileReadStream is(fp, readBuffer, 
				sizeof(readBuffer)); 

		// Parse the JSON document 
		rapidjson::Document doc; 
		doc.ParseStream(is); 

		// Check if the document is valid 
		if (doc.HasParseError()) { 
			printf( "Error: failed to parse JSON document");
			std::cerr << "Error: failed to parse JSON document"
				<< std::endl; 
			fclose(fp); 
			return 1; 
		} 

		fclose(fp); 

		if (doc.HasMember("SignalID") && doc["SignalID"].IsInt()) { 
			int HeaderPatternID = doc["SignalID"].GetInt(); 
			printf("SignalID:%d\n ",HeaderPatternID);
			if (HeaderPatternID == masterCycle.wPatternId[patternID])
			{
				printf("PatternID matches");
				std::cout<< "PatternID matches" << std::endl;
			}
			else
			{
				printf("ERROR: PatternID NOT mached");
				std::cout<< "ERROR: PatternID NOT mached" << std::endl;
				return -1;
			}
		}

		if (doc.HasMember("CycleMax") && doc["CycleMax"].IsInt()) { 
			masterCycle.wavePatternSC[patternID].subCycleMax = doc["CycleMax"].GetInt(); 
			printf("subCycleMax:%d\n ", masterCycle.wavePatternSC[patternID].subCycleMax );
			std::cout << "CycleMax: " << masterCycle.wavePatternSC[patternID].subCycleMax << std::endl; 
		} 

		if (doc.HasMember("CycleId") && doc["CycleId"].IsArray()) { 
			const rapidjson::Value& subCycleGIdValue = doc["CycleId"]; 
			printf("CycleId:%d\n", subCycleGIdValue.Size());
			std::cout << "CycleId" << "["<< subCycleGIdValue.Size() << "]:"; 
			for (rapidjson::SizeType i = 0; i < subCycleGIdValue.Size(); i++) { 
				if (subCycleGIdValue[i].IsInt()) 
				{ 
					masterCycle.wavePatternSC[patternID].subCycleGId[i] =  subCycleGIdValue[i].GetInt(); 
					std::cout << masterCycle.wavePatternSC[patternID].subCycleGId[i] << " "; 
				} 
			} 
			std::cout << std::endl;
		}	
		if (doc.HasMember("CycleRepatCount") && doc["CycleRepatCount"].IsArray()) { 
			const rapidjson::Value& subCycleRepatCountValue = doc["CycleRepatCount"]; 
			std::cout << "CycleRepatCount" << "["<< subCycleRepatCountValue.Size() << "]:"; 
			printf("CycleRepatCountValue:%d\n" , subCycleRepatCountValue.Size() );
			for (rapidjson::SizeType i = 0; i < subCycleRepatCountValue.Size();i++) { 
				if (subCycleRepatCountValue[i].IsInt()) 
				{ 
					masterCycle.wavePatternSC[patternID].subCycleRepatCount[i] = subCycleRepatCountValue[i].GetInt(); 
					std::cout << masterCycle.wavePatternSC[patternID].subCycleRepatCount[i] << " "; 
				} 
			} 
			std::cout << std::endl;
		}
	}
	std::cout << std::endl; 
	return 0; 
}


float GUIConnect::GetST_FromJson()
{
	//std::string fileName = "/home/erl/ERL/Hydrive/Json/Signal_Data/" + feedback_file + ".json";
	std::string fileName = "/home/erl/ERL/Hydrive/Json/Signal_Data/Distance.json";

	FILE* fp = fopen(fileName.c_str(), "rb");
	if (!fp)
	{
		printf("GetST_FromJson: unable to open file\n");
		return 0.0f;
	}

	char readBuffer[65536];
	rapidjson::FileReadStream is(fp, readBuffer, sizeof(readBuffer));

	rapidjson::Document doc;
	doc.ParseStream(is);
	fclose(fp);

	if (doc.HasParseError())
	{
		printf("GetST_FromJson: JSON parse error\n");
		return 0.0f;
	}

	if (doc.HasMember("metadata") && doc["metadata"].IsObject())
	{
		const rapidjson::Value& meta = doc["metadata"];
		if (meta.HasMember("ST") && meta["ST"].IsNumber())
		{
			float st = meta["ST"].GetFloat();
			//printf("GetST_FromJson: ST_ = %.3f\n", st);
			return st;
		}
	}

	printf("GetST_FromJson: ST not found, returning 0\n");
	return 0.0f;
}


int GUIConnect::ParseJsonUpdateBuffer(int bufIndex, uint8_t SubCycleID,std::vector<float> *CV_Angle_v) 
{ 
	// Open the file 
	printf("ParseJsonUpdateBuffer\n");
	std::string fileName = "/home/erl/ERL/Hydrive/Json/Signal_Data/"+ feedback_file+".json";
	printf("FileName[%s]\n",fileName.c_str());
	FILE* fp = fopen(fileName.c_str(),"rb");
	if (!fp) { 
		printf(" Error: unable to open file \n" );
		std::cerr << "Error: unable to open file"<< std::endl; 
		return 1; 
	} 

	char readBuffer[65536]; 
	rapidjson::FileReadStream is(fp, readBuffer,sizeof(readBuffer)); 

	rapidjson::Document doc; 
	doc.ParseStream(is); 

	if (doc.HasParseError()) { 
		printf("Error: failed to parse JSON document");
		std::cerr << "Error: failed to parse JSON document"<< std::endl; 
		fclose(fp); 
		return 1; 
	} 

	fclose(fp); 

	if (doc.HasMember("Duration") && doc["Duration"].IsInt()) 
	{ 
		std::cout << "Duration: " << doc["Duration"].GetInt() << std::endl; 
		CycleDuration[bufIndex] = doc["Duration"].GetInt();
	} 

	float St=0;


	if (doc.HasMember("metadata") && doc["metadata"].IsObject()) {
		const rapidjson::Value& meta = doc["metadata"];


		if (meta.HasMember("wave_type") && meta["wave_type"].IsString()) {
			Wave_type = meta["wave_type"].GetString();
			std::cout << "Wave_type: " << Wave_type << std::endl;
		}

		if (meta.HasMember("frequency_hz") && meta["frequency_hz"].IsNumber()) {
			float frequency = meta["frequency_hz"].GetFloat();
			Frequency_Hz	=frequency; 
			std::cout << "Frequency: " << frequency << std::endl;
		}

		if (meta.HasMember("sample_rate_hz") && meta["sample_rate_hz"].IsNumber()) {
			float sampleRate = meta["sample_rate_hz"].GetFloat();
			std::cout << "Sample Rate Hz: " << sampleRate << std::endl;
			std::cout << "Sample Rate time in ns: " << (float)(1/sampleRate)*1'000'000'000 << std::endl;
			SampleTimeNS	=	(float)(1/sampleRate)*1'000'000'000;
		}

		if (meta.HasMember("duration_s") && meta["duration_s"].IsNumber()) {
			float duration = meta["duration_s"].GetFloat();
			std::cout << "Duration: " << duration << std::endl;
		}

		if (meta.HasMember("amplitude_v") && meta["amplitude_v"].IsNumber()) {
			float amplitude = meta["amplitude_v"].GetFloat();
			std::cout << "Amplitude: " << amplitude << std::endl;
			Amp = amplitude;

		}

		if (meta.HasMember("ST") && meta["ST"].IsNumber()) {
			float amplitude = meta["ST"].GetFloat();
			std::cout << "ST: " << amplitude << std::endl;
			St=amplitude;
			ST_ = St;
			if(ST_ != 0){
				//IDLE_pop_fill();
			}
		}

		if (meta.HasMember("samples_per_cycle") && meta["samples_per_cycle"].IsInt()) {
			int samplesPerCycle = meta["samples_per_cycle"].GetInt();
			//CycleDuration[bufIndex] = samplesPerCycle;
			std::cout << "Samples per Cycle: " << samplesPerCycle << std::endl;
		}

		if (meta.HasMember("num_samples") && meta["num_samples"].IsInt()) {
			int numSamples = meta["num_samples"].GetInt();
			std::cout << "Num Samples: " << numSamples << std::endl;
		}
	}

	Total_Amp = Amp - St ;


	if (doc.HasMember("x_data") && doc["x_data"].IsArray()) { 
		const rapidjson::Value& CVTime= doc["x_data"]; 
		std::cout << "x_data: "; 
		CycleDuration[bufIndex] = CVTime.Size();
		//std::cout << "Size is :: "<<CycleDuration[bufIndex]<<CVTime.Size()<<"\n";
		for (rapidjson::SizeType i = 0; i < CVTime.Size();i++) { 
			cycleParseCount++;
			CV_Time[bufIndex][i] = CVTime[i].GetFloat(); 
			CV_Angle_v->push_back(CVTime[i].GetFloat());
		} 
		std::cout << std::endl;
	}
	if (doc.HasMember("y_data") && doc["y_data"].IsArray()) { 
		const rapidjson::Value& CVAngle= doc["y_data"]; 
		std::cout << "y_data: "; 
		CycleDuration[bufIndex] = CVAngle.Size();
		if(CVAngle[0].GetDouble() != 0)
		{
			BIAS_MODE=true;
		}
		else
		{
			BIAS_MODE=false;
		}
		double maxVal = CVAngle[0].GetDouble();
		double minVal = CVAngle[0].GetDouble();
		double maxPos = 0;
		double minPos = 0;

		for (rapidjson::SizeType i = 0; i < CVAngle.Size();i++) { 
			cycleParseCount++;
			double val = CVAngle[i].GetDouble();
			if (val > maxVal)
			{
				maxVal = val;
				maxPos = i;
			}
			if (val < minVal)
			{
				minVal = val;
				minPos = i;
			}
			CV_Angle[bufIndex][i] = CVAngle[i].GetFloat(); 
			std::cout<<CV_Angle[bufIndex][i]<<",";
		} 
		std::cout << std::endl;
		std::cout << "Max value of Y data is: " << maxVal <<"Position is ::"<<maxPos<<"\n";
		Pos_UL=maxPos;
		std::cout << "Min value of Y data is: " << minVal <<"Position is ::"<<minPos<<"\n";
		Pos_LL=minPos;
		Val_UL=maxVal;
		Val_LL=minVal;
	}
	return 0; 
}




int GUIConnect::ReadLimitJSON() 
{ 
	// Open the file 
	printf("ParseLimiterJSON\n");
	std::string fileName = "/home/erl/Hydrive/Json/hydrive_data.json";
	printf("FileName[%s]\n",fileName.c_str());
	FILE* fp = fopen(fileName.c_str(),"rb");
	if (!fp) { 
		printf(" Error: unable to open file \n" );
		std::cerr << "Error: unable to open file"<< std::endl; 
		return 1; 
	} 

	char readBuffer[65536]; 
	rapidjson::FileReadStream is(fp, readBuffer,sizeof(readBuffer)); 

	rapidjson::Document doc; 
	doc.ParseStream(is); 

	if (doc.HasParseError()) { 
		printf("Error: failed to parse JSON document");
		std::cerr << "Error: failed to parse JSON document"<< std::endl; 
		fclose(fp); 
		return 1; 
	} 

	fclose(fp); 

	if(feedback_file == "Force")
	{
		if (doc.HasMember("Force_PU") && doc["Force_PU"].IsFloat()) 
		{ 
			std::cout << "Force_PU" << doc["Force_PU"].GetFloat() << std::endl; 
			PU_plus = doc["Force_PU"].GetFloat();
		} 
		if (doc.HasMember("Force_PL") && doc["Force_PL"].IsFloat()) 
		{ 
			std::cout << "Force_PL" << doc["Force_PL"].GetFloat() << std::endl; 
			PL_plus = doc["Force_PL"].GetFloat();
		} 

		if (doc.HasMember("Force_LU") && doc["Force_LU"].IsFloat()) 
		{ 
			std::cout << "Force_LU" << doc["Force_LU-"].GetFloat() << std::endl; 
			PU_minus = doc["Force_LU"].GetFloat();
		} 
		if (doc.HasMember("Force_LL") && doc["Force_LL"].IsFloat()) 
		{ 
			std::cout << "Force_LL" << doc["Force_LL"].GetFloat() << std::endl; 
			PL_minus = doc["Force_LL"].GetFloat();
		} 



	}
	if(feedback_file == "Distance")
	{
		std::cout<<"Inside Distance Data\n";

		if (doc.HasMember("distance_PU") && doc["distance_PU"].IsString()) 
		{ 
			std::cout << "distance_PU" << doc["distance_PU"].GetString() << std::endl; 
			PU_plus = std::stod(doc["distance_PU"].GetString());
		} 
		if (doc.HasMember("distance_PL") && doc["distance_PL"].IsString()) 
		{ 
			std::cout << "distance_PL" << doc["distance_PL"].GetString() << std::endl; 
			PL_plus = std::stod(doc["distance_PL"].GetString());
		} 

		if (doc.HasMember("distance_LU") && doc["distance_LU"].IsString()) 
		{ 
			std::cout << "distance_LU" << doc["distance_LU"].GetString() << std::endl; 
			PU_minus = std::stod(doc["distance_LU"].GetString());
		} 
		if (doc.HasMember("distance_LL") && doc["distance_LL"].IsString()) 
		{ 
			std::cout << "distance_LL" << doc["distance_LL"].GetString() << std::endl; 
			PL_minus = std::stod(doc["distance_LL"].GetString());
		} 
	}

}





