

#include "./BSP/TEMP/TEMP.h"

float    temperature;

void TEMP_init(void)
{
	iic_init();									/* 初始化IIC */
	ADS1110_Init();
}


double GET_TEMP(void)
{
	volatile double TEMP_ADC;					//ADC采集数字量
	volatile double TEMP_VOLTAGE;				//ADC电压值	
	volatile double TEMP_RES;					//ADC采集电阻阻值
	volatile double NTC_RES;					//NTC电阻阻值
	volatile double TEMP;						//温度值

	//TEMP_ADC = adc_get_result_average(ADC_ADCX_CHY, 10);/* 获取ADC通道的转换值，10次取平均 */
	TEMP_ADC = ads1110_value();
	
	TEMP_VOLTAGE = 	2.048 * TEMP_ADC  / 32768 ;		//ADC数字量转换为电压值	
	
//	printf("TEMP_VOLTAGE = %lf\r\n", TEMP_VOLTAGE);				//测试用
	
	TEMP_RES= SAMP_RES * (TEMP_VOLTAGE/(TEMP_VREF - TEMP_VOLTAGE));
	
	//printf("TEMP_RES = %lf\r\n", TEMP_RES);						//测试用
	TEMP = 1/(1/NTC_B*log(TEMP_RES/NTC_R)+1/(T_K+T)) - T_K;
	//printf("TEMP = %lf\r\n", TEMP);						//测试用
	return TEMP;
}


