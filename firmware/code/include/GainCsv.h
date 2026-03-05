#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <limits>
#include <cmath>

class LUTReader
{
        private:

                std::vector<std::vector<double>> table;

        public:

                static double CS_Interpolation(double pos,double X1,double X2,double Y1,double Y2)
                {
                        return (Y1+(((pos-X1)*(Y2-Y1))/(X2-X1)));
                }

                bool loadCSV(const std::string& filename)
                {
                        std::ifstream file(filename);

                        if(!file.is_open())
                        {
                                std::cerr<<"Error opening CSV file\n";
                                return false;
                        }

                        std::string line;
                        bool header=true;
			table.clear();

                        while(std::getline(file,line))
                        {
                                std::stringstream ss(line);
                                std::string cell;

                                if(header)
                                {
                                        header=false;
                                        continue;
                                }

                                std::vector<double> row;

                                int col=0;

                                while(std::getline(ss,cell,','))
                                {
                                        if(col==0)
                                        {
                                                col++;
                                                continue;
                                        }

                                        if(cell=="NAN")
                                                row.push_back(std::numeric_limits<double>::quiet_NaN());
                                        else
                                                row.push_back(std::stod(cell));

                                        col++;
                                }

                                table.push_back(row);
                        }

                        file.close();

                        return true;
                }

                double getValue(int mm,int hz)
                {
                        if(mm<0 || hz<0 || mm>=table.size() || hz>=table[0].size())
                        {
                                std::cerr<<"Index out of bounds\n";
                                return std::numeric_limits<double>::quiet_NaN();
                        }

                        return table[mm][hz];
                }

                double getInterpolatedValue(double mm,int hz)
                {
                        int mm_low  = floor(mm);
                        int mm_high = ceil(mm);


                        if(mm_low == mm_high)
                            return table[mm_low][hz];

                        if(mm_low < 0 || hz < 0)
                                return std::numeric_limits<double>::quiet_NaN();

                        if(mm_high >= table.size())
                                mm_high = table.size()-1;

                        if(hz >= table[0].size())
                                return std::numeric_limits<double>::quiet_NaN();

                        double Y1 = table[mm_low][hz];
                        double Y2 = table[mm_high][hz];

                        if(std::isnan(Y1) || std::isnan(Y2))
                        {
                                std::cerr<<"Interpolation failed due to NaN value\n";
                                return std::numeric_limits<double>::quiet_NaN();
                        }

                        return CS_Interpolation(mm,mm_low,mm_high,Y1,Y2);
                }

                int getMaxMM() const
                {
                        return table.size();
                }

                int getMaxHZ() const
                {
                        if(table.empty()) return 0;
                        return table[0].size();
                }
};
