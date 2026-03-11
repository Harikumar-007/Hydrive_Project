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

    /* ================= Linear Interpolation ================= */
    static double CS_Interpolation(double pos,
                                   double X1, double X2,
                                   double Y1, double Y2)
    {
        if (X2 == X1)
            return Y1;

        return (Y1 + (((pos - X1) * (Y2 - Y1)) / (X2 - X1)));
    }

    /* ================= CSV Loader ================= */
    bool loadCSVSection(const std::string& filename,
                        const std::string& sectionName)
    {
        std::ifstream file(filename);

        if (!file.is_open())
        {
            std::cerr << "ERROR: Cannot open file: "
                      << filename << std::endl;
            return false;
        }

        table.clear();

        std::string line;
        bool inSection = false;
        bool skipHeader = false;
        int expectedCols = -1;
        int rowIndex = 0;

        while (std::getline(file, line))
        {
            if (!line.empty() && line.back() == '\r')
                line.pop_back();

            /* ===== Section detection ===== */
            if (line == sectionName)
            {
                inSection = true;
                skipHeader = true;
                continue;
            }

            if (!inSection)
                continue;

            if (line.empty())
                break;

            /* ===== Skip header row ===== */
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
                if (col++ == 0)
                    continue; // skip mm index

                if (cell == "NAN" ||
                    cell == "nan" ||
                    cell == "NaN" ||
                    cell.empty())
                {
                    row.push_back(
                        std::numeric_limits<double>::quiet_NaN());
                }
                else
                {
                    try
                    {
                        row.push_back(std::stod(cell));
                    }
                    catch (...)
                    {
                        std::cerr << "Invalid value in CSV\n";
                        row.push_back(
                            std::numeric_limits<double>::quiet_NaN());
                    }
                }
            }

            if (row.empty())
                continue;

            /* ===== Column size validation ===== */
            if (expectedCols == -1)
                expectedCols = row.size();

            if ((int)row.size() != expectedCols)
            {
                std::cerr << "CSV column mismatch at row "
                          << rowIndex
                          << " expected "
                          << expectedCols
                          << " got "
                          << row.size()
                          << std::endl;
                return false;
            }

            table.push_back(row);
            rowIndex++;
        }

        file.close();

        if (table.empty())
        {
            std::cerr << "ERROR: Section "
                      << sectionName
                      << " not found or empty\n";
            return false;
        }

        std::cout << "Loaded section "
                  << sectionName
                  << " | rows(mm)="
                  << table.size()
                  << " cols(hz)="
                  << table[0].size()
                  << std::endl;

        return true;
    }

    /* ================= Direct Value ================= */
    double getValue(int mm, int hz) const
    {
        if (table.empty())
        {
            std::cerr << "LUT empty\n";
            return std::numeric_limits<double>::quiet_NaN();
        }

        if (mm < 0 || mm >= (int)table.size())
        {
            std::cerr << "MM index out of bounds\n";
            return std::numeric_limits<double>::quiet_NaN();
        }

        if (hz < 0 || hz >= (int)table[mm].size())
        {
            std::cerr << "HZ index out of bounds\n";
            return std::numeric_limits<double>::quiet_NaN();
        }

        return table[mm][hz];
    }

    /* ================= Interpolated Value ================= */
    double getInterpolatedValue(double mm, int hz) const
    {
        if (table.empty())
            return std::numeric_limits<double>::quiet_NaN();

        if (hz < 0 || hz >= (int)table[0].size())
        {
            std::cerr << "HZ out of range\n";
            return std::numeric_limits<double>::quiet_NaN();
        }

        if (mm < 0)
            mm = 0;

        if (mm > table.size() - 1)
            mm = table.size() - 1;

        int mm_low = (int)std::floor(mm);
        int mm_high = (int)std::ceil(mm);

        if (mm_low >= (int)table.size() ||
            mm_high >= (int)table.size())
        {
            std::cerr << "MM index overflow\n";
            return std::numeric_limits<double>::quiet_NaN();
        }

        double Y1 = table[mm_low][hz];
        double Y2 = table[mm_high][hz];

        if (std::isnan(Y1) || std::isnan(Y2))
        {
            std::cerr << "Interpolation failed (NaN)\n";
            return std::numeric_limits<double>::quiet_NaN();
        }

        if (mm_low == mm_high)
            return Y1;

        return CS_Interpolation(mm,
                                mm_low,
                                mm_high,
                                Y1,
                                Y2);
    }

    /* ================= Info ================= */
    int getMaxMM() const
    {
        return table.size();
    }

    int getMaxHZ() const
    {
        if (table.empty())
            return 0;

        return table[0].size();
    }
};
