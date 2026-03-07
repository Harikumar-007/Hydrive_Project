#pragma once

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

		static double CS_Interpolation(double pos, double X1, double X2,
		                               double Y1, double Y2)
		{
			return (Y1 + (((pos - X1) * (Y2 - Y1)) / (X2 - X1)));
		}

		bool loadCSVSection(const std::string& filename,
		                    const std::string& sectionName)
		{
			std::ifstream file(filename);

			if (!file.is_open())
			{
				std::cerr << "Error opening CSV file: " << filename << "\n";
				return false;
			}

			table.clear();

			std::string line;
			bool inSection  = false;
			bool skipHeader = false;

			while (std::getline(file, line))
			{
				if (!line.empty() && line.back() == '\r')
					line.pop_back();

				if (line == sectionName)
				{
					inSection  = true;
					skipHeader = true;
					continue;
				}

				if (!inSection)  continue;
				if (line.empty()) break;

				if (skipHeader)
				{
					skipHeader = false;
					continue;
				}

				std::stringstream ss(line);
				std::string cell;
				std::vector<double> row;
				int col = 0;

				while (std::getline(ss, cell, ','))
				{
					if (col++ == 0) continue;   // skip mm index label

					if (cell == "NAN" || cell == "nan" || cell == "NaN")
						row.push_back(std::numeric_limits<double>::quiet_NaN());
					else
						row.push_back(std::stod(cell));
				}

				if (!row.empty())
					table.push_back(row);
			}

			file.close();

			if (table.empty())
			{
				std::cerr << "Section '" << sectionName
				          << "' not found or empty in " << filename << "\n";
				return false;
			}

			return true;
		}

		double getValue(int mm, int hz) const
		{
			if (mm < 0 || hz < 0 ||
			    mm >= (int)table.size() ||
			    hz >= (int)table[0].size())
			{
				std::cerr << "Index out of bounds\n";
				return std::numeric_limits<double>::quiet_NaN();
			}

			return table[mm][hz];
		}

		double getInterpolatedValue(double mm, int hz) const
		{
			int mm_low  = (int)std::floor(mm);
			int mm_high = (int)std::ceil(mm);

			if (mm_low < 0 || hz < 0)
				return std::numeric_limits<double>::quiet_NaN();

			if (mm_high >= (int)table.size())
				mm_high = (int)table.size() - 1;

			if (hz >= (int)table[0].size())
				return std::numeric_limits<double>::quiet_NaN();

			if (mm_low == mm_high)
				return table[mm_low][hz];

			double Y1 = table[mm_low][hz];
			double Y2 = table[mm_high][hz];

			if (std::isnan(Y1) || std::isnan(Y2))
			{
				std::cerr << "Interpolation failed due to NaN value\n";
				return std::numeric_limits<double>::quiet_NaN();
			}

			return CS_Interpolation(mm, mm_low, mm_high, Y1, Y2);
		}

		int getMaxMM() const { return (int)table.size(); }
		int getMaxHZ() const { return table.empty() ? 0 : (int)table[0].size(); }
};
