#pragma once

#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>

class UserGainReader
{
	private:
		std::vector<double> gain_headers;
		std::vector<double> kp_values;
		std::vector<double> ki_values;

		static double interpolate(double x, double x1, double x2, double y1, double y2)
		{
			if (x2 == x1) return y1;
			return y1 + ((x - x1) * (y2 - y1)) / (x2 - x1);
		}

	public:

		bool loadSection(const std::string& filename, const std::string& section)
		{
			std::ifstream file(filename);

			if (!file.is_open())
			{
				std::cerr << "Error opening CSV\n";
				return false;
			}

			gain_headers.clear();
			kp_values.clear();
			ki_values.clear();

			std::string line;
			bool inSection = false;

			while (std::getline(file, line))
			{
				if (!line.empty() && line.back() == '\r')
					line.pop_back();

				// detect section
				auto trim = [](std::string& s)
				{
					if (!s.empty() && s.back() == '\r')
						s.pop_back();
				};

				trim(line);

				if (line == section)
				{
					inSection = true;

					// next line = header
					if (!std::getline(file, line))
						return false;

					std::stringstream ss(line);
					std::string cell;
					int col = 0;

					while (std::getline(ss, cell, ','))
					{
						if (col++ == 0) continue;
						gain_headers.push_back(std::stod(cell));
					}

					// next line = kp
					if (!std::getline(file, line))
						return false;

					std::stringstream kp_ss(line);
					std::vector<std::string> tokens;

					while (std::getline(kp_ss, cell, ','))
						tokens.push_back(cell);

					for (size_t i = 1; i < tokens.size(); ++i)
						kp_values.push_back(std::stod(tokens[i]));

					// next line = ki
					if (!std::getline(file, line))
						return false;

					std::stringstream ki_ss(line);
					tokens.clear();

					while (std::getline(ki_ss, cell, ','))
						tokens.push_back(cell);

					for (size_t i = 1; i < tokens.size(); ++i)
						ki_values.push_back(std::stod(tokens[i]));

					file.close();
					return true;
				}
			}

			file.close();
			std::cerr << "Section not found: " << section << "\n";
			return false;
		}

		bool getValues(float gain, float& kp, float& ki)
		{
			// exact match
			for (size_t i = 0; i < gain_headers.size(); ++i)
			{
				if (std::fabs(gain_headers[i] - gain) < 1e-9)
				{
					kp = kp_values[i];
					ki = ki_values[i];
					return true;
				}
			}

			// interpolation
			for (size_t i = 0; i < gain_headers.size() - 1; ++i)
			{
				double g1 = gain_headers[i];
				double g2 = gain_headers[i + 1];

				if (gain >= g1 && gain <= g2)
				{
					kp = interpolate(gain, g1, g2, kp_values[i], kp_values[i + 1]);
					ki = interpolate(gain, g1, g2, ki_values[i], ki_values[i + 1]);
					return true;
				}
			}

			std::cerr << "Gain out of range\n";
			return false;
		}
};

