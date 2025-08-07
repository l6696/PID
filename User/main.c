/**
 ****************************************************************************************************
 * @file        main.c
 * @author      ����ԭ���Ŷ�(ALIENTEK)
 * @version     V1.0
 * @date        2020-04-20
 * @brief       ������ ʵ��
 * @license     Copyright (c) 2020-2032, �������������ӿƼ����޹�˾
 ****************************************************************************************************
 * @attention
 *
 * ʵ��ƽ̨:����ԭ�� MiniSTM32 V4������
 * ������Ƶ:www.yuanzige.com
 * ������̳:www.openedv.com
 * ��˾��ַ:www.alientek.com
 * �����ַ:openedv.taobao.com
 *
 ****************************************************************************************************
 */

#include "stm32f1xx_it.h"
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/LED/led.h"
#include "./BSP/ADC/adc.h"

#include "./BSP/PID/PID.h"
#include "./BSP/DAC/dac.h"
#include "./BSP/ADN8833/ADN8833.h"

#include "./BSP/TEMP/TEMP.h"
#include "./BSP/IIC/myiic.h"
#include "./BSP/ADS1110/ADS1110.h"

#include "./BSP/TIMER/gtim.h"

uint8_t	temp_command[11] 			=	{0xAA, 0xAF, 0x51, 0x00, 0x00, 0x00, 0x55, 0xFF, 0xAA, 0x0D, 0x0A};


int main(void)
{
    uint16_t times = 0; 
    uint32_t P_init = 0;
    uint32_t I_init = 0;
    uint32_t D_init = 0;
	volatile uint16_t adcx;
	volatile double TEM;
	volatile double VTEC;
	volatile double VTEC_VOLTAGE;
	volatile double V;
	volatile double ITEC;
	volatile double ITEC_VOLTAGE;
	volatile double I;
	volatile double pid_TEM;
	
	//float 	 volt_duty    = 0;
	uint32_t   temp_1000;
	
	HAL_Init();                                 /* ��ʼ��HAL�� */
    sys_stm32_clock_init(RCC_PLL_MUL9);         /* ����ʱ��,72M */
    delay_init(72);                             /* ��ʼ����ʱ���� */
    led_init();                                 /* ����STM32����LED��صļĴ��� */
	usart_init(115200);                     	/* ���ڳ�ʼ��Ϊ115200 */
	
	gtim_timx_int_init(1000 - 1, 7200 - 1); 	/* 10Khz�ļ���Ƶ�ʣ�����1K��Ϊ100ms */
	
	TEMP_init();
//DAC DMA�����ѹֵ������ADN8833
	dac_value_voltage_set(1250);
	dac_dma_value_init(1, (uint32_t)&DAC1->DHR12R1, (uint32_t)g_dac_value_buf);
	dac_dma_value_enable(1, 1, 100 - 1, 720 - 1); /* 1Khz����Ƶ��, 1���� */
//��ʼADN8833	
	ADN8833_init();
	adc_init();                             	/* ��ʼ��ADC */
	ADN8833_EN(1); 
//PID��ʼ��
    P_float = 1.2;
    I_float = 0.0788;
    D_float = 0.02;
    
    P_init = Float_To_Uint32(P_float * 10000);
    printf("P_init = %d \r\n",P_init);
    I_init = Float_To_Uint32(I_float * 10000);
    printf("I_init = %d \r\n",I_init);
    D_init = Float_To_Uint32(D_float * 10000);
    printf("D_init = %d \r\n",D_init);
    
    PID_reply_command[3] = (uint8_t)(P_init >> 16);
    PID_reply_command[4] = (uint8_t)(P_init >> 8);
    PID_reply_command[5] = (uint8_t)(P_init);
    
    PID_reply_command[6] = (uint8_t)(I_init >> 16);
    PID_reply_command[7] = (uint8_t)(I_init >> 8);
    PID_reply_command[8] = (uint8_t)(I_init);
    
    PID_reply_command[9] = (uint8_t)(D_init >> 16);
    PID_reply_command[10]= (uint8_t)(D_init >> 8);
    PID_reply_command[11]= (uint8_t)(D_init);
    

//	PID_Init(&temp_pid, 1000, 0.1, 0.1, 1000, -1000); // 原版PID
	// PID_Init(&temp_pid, P_float, I_float, D_float, 1000, -1000); // 原版PID保留备用
    
    // 使用智能PID接口 - 无缝升级到工业级PID
    Smart_PID_Init(P_float, I_float, D_float, 1000, -1000, 60.0); // 集成初始化和目标设定
	
//	delay_ms(500);
	
    while(1)
    {
	 times ++;
	 if (times % 10  == 0)
	 {
		 //HAL_Delay(10);
		 //HAL_InitTick();
		//current_time = HAL_GetTick();
		//printf("current_time = %d\r\n",current_time);
		//dt = (current_time - last_time) / 1000.0f; // ת��Ϊ��
		//last_time = current_time;
		
		temperature = GET_TEMP();
		//printf("T = %f\r\n",temperature); 
		temp_1000 = temperature * 100000;
		temp_command[3] = (uint32_t)temp_1000 >> 16;
		temp_command[4] = (uint32_t)temp_1000 >> 8;
		temp_command[5] = (uint32_t)temp_1000;
		HAL_UART_Transmit(&uartx_handler,(uint8_t*)temp_command,11,1000);
		temp_command[3] = 0;
		temp_command[4] = 0;
		temp_command[5] = 0;
		
//		temp_command[6] = 0;
//		temp_command[7] = 0;
//		temp_command[8] = 0;
		 
		//volt_duty = PID_Calculate(&temp_pid, temperature, dt);
		//printf("V = %f\r\n",volt_duty);
		//dac_value_voltage_set(volt_duty + 1250);
	 }
		
//	 if (times % 200 == 0 ) 
//	 {
//		 TEM = GET_TEMP();
//		 printf("TEMP = %lf\r\n", TEM);						//������
//		 
////		 VTEC = adc_get_result_average(ADC_ADCX_CH1, 5);	/* ��ȡADCͨ����ת��ֵ��10��ȡƽ�� */
////		 VTEC_VOLTAGE = 	3.300000 * VTEC  / 4096 ;		//ADC������ת��Ϊ��ѹֵ	
////		 printf("VTEC_VOLTAGE = %lf\r\n", VTEC_VOLTAGE);	//������
////		 V = (VTEC_VOLTAGE - 1.25000)/0.25; 
////		 printf("V = %lf\r\n", V);	//������
////		 ITEC = adc_get_result_average(ADC_ADCX_CH2, 5);	/* ��ȡADCͨ����ת��ֵ��10��ȡƽ�� */
////		 ITEC_VOLTAGE = 	3.300000 * ITEC  / 4096 ;		//ADC������ת��Ϊ��ѹֵ	
////		 printf("ITEC_VOLTAGE = %lf\r\n", ITEC_VOLTAGE);	//������
////		 I = (ITEC_VOLTAGE - 1.25000)/0.525;
////		 printf("I = %lf\r\n", I);	//������
//		 
//	 }
	 if (times % 50  == 0) LED0_TOGGLE();
	 if (times % 5001 == 0 ) times =0;
	delay_ms(10);                              /* LED0 �� */
    }


}

























