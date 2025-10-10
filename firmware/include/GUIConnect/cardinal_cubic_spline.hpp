#include <iostream>
#include <bits/stdc++.h>


#ifndef CARDNIAL_CUBIC_SPLINE_ERL
#define CARDNIAL_CUBIC_SPLINE_ERL
class spline_erl
{
	private:

		//std::vector<double,double> ErlSpline;
		std::vector<std::pair<double, double>> ErlSpline;


		double CS_Interpolation(double pos,double X1,double X2,double Y1,double Y2)
		{
			//std::cout<<"Pos ::"<<pos;
			return (Y1+(((pos-X1)*(Y2-Y1))/(X2-X1)));

		}
	public:
		void SplineInterpolator(const std::vector<double> x, const std::vector<double> y,std::vector<std::pair<double, double>>* ptrErlSpline)
		{
			printf("Into the Interpolator\n");
			for(int i=0;i<(int)(x.size());i++)
			{
				printf("Into the X data loop\n");
				for(int j=1;j<101;j++)
				{
					printf("Into the Y data loop\n");
					if(i != (int)(x.size())-1)
					{
						printf("Into the IF data loop\n");
						ptrErlSpline->push_back(std::make_pair((double)j/10000 + x[i], CS_Interpolation((double)j/1000 + x[i],x[i],x[i+1],y[i],y[i+1])));
						printf("Time :: %lf Data::%lf\n",(double)j/10000 + x[i],CS_Interpolation((double)j/1000 + x[i],x[i],x[i+1],y[i],y[i+1]));
					}
					else
					{
						printf("Into the ELSE data loop\n");
						ptrErlSpline->push_back(std::make_pair((double)x[i],(double)y[i]));
						printf("Time :: %lf Data::%lf\n",(double)j/10000 + x[i],CS_Interpolation((double)j/1000 + x[i],x[i],x[i+1],y[i],y[i+1]));
						break;
					}
				}
			}
		}
};
#endif
