#ifndef __TEMP_H
#define __TEMP_H


#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/IIC/myiic.h"
#include "./BSP/ADS1110/ADS1110.h"

#include "math.h"    //数学公式


#define TEMP_VREF  	2.04800	
#define	SAMP_RES   	10000.0000

#define	RX_RES   	10000.0000

#define NTC_B 		3435.0000
#define T 			25.000000
#define NTC_R 		10000.0000

#define T_K 		273.15000

extern float temperature;

void TEMP_init(void);
double GET_TEMP(void);

#endif 


