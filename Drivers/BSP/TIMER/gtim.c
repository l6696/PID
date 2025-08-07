/**
 ****************************************************************************************************
 * @file        gtim.c
 * @author      ����ԭ���Ŷ�(ALIENTEK)
 * @version     V1.3
 * @date        2020-04-20
 * @brief       ͨ�ö�ʱ�� ��������
 * @license     Copyright (c) 2020-2032, �������������ӿƼ����޹�˾
 ****************************************************************************************************
 * @attention
 *
 * ʵ��ƽ̨:����ԭ�� STM32F103������
 * ������Ƶ:www.yuanzige.com
 * ������̳:www.openedv.com
 * ��˾��ַ:www.alientek.com
 * �����ַ:openedv.taobao.com
 *
 * �޸�˵��
 * V1.0 20200420
 * ��һ�η���
 *
 ****************************************************************************************************
 */

#include "./BSP/TIMER/gtim.h"
#include "./BSP/PID/PID.h"
#include "./BSP/TEMP/TEMP.h"
#include "./BSP/DAC/dac.h"
#include "./SYSTEM/usart/usart.h"
/******************************************************************************************/

/* ��ʱ�����þ�� ���� */
TIM_HandleTypeDef g_timx_handle; /* ��ʱ��x��� */

float 	 volt_duty;
uint32_t   duty_1000;
uint8_t	duty_command[11] 			=	{0xAA, 0xAF, 0x52, 0x00, 0x00, 0x00, 0x55, 0xFF, 0xAA, 0x0D, 0x0A};


/******************************************************************************************/
/* HAL ͨ�ûص��ӿں��� */

/**
 * @brief       ��ʱ�������жϻص�����
 * @param        htim:��ʱ�����ָ��
 * @note        �˺����ᱻ��ʱ���жϺ�����ͬ���õ�
 * @retval      ��
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == (&g_timx_handle)) /* ͨ�ö�ʱ���ж�ʵ��ص�ִ�е����� */
    {
        // volt_duty = PID_Calculate(&temp_pid, temperature, 100); // 原版PID调用
        volt_duty = Smart_PID_Calculate(temperature, 100); // 使用智能PID接口
		//uint32_t   duty_1000 = volt_duty * 100000;
		duty_command[3] = 0;
		duty_command[4] = (uint16_t)volt_duty >> 8;
		duty_command[5] = (uint16_t)volt_duty;
		//HAL_UART_Transmit(&uartx_handler,(uint8_t*)duty_command,12,1000);
		duty_command[4] = 0;
		duty_command[5] = 0;
		
		//printf("V = %f\r\n",volt_duty);
		
		dac_value_voltage_set(volt_duty + 1250);
    }
}

/**
 * @brief       ͨ�ö�ʱ��TIMX��ʱ�жϳ�ʼ������
 * @note
 *              ͨ�ö�ʱ����ʱ������APB1,��PPRE1 �� 2��Ƶ��ʱ��
 *              ͨ�ö�ʱ����ʱ��ΪAPB1ʱ�ӵ�2��, ��APB1Ϊ36M, ���Զ�ʱ��ʱ�� = 72Mhz
 *              ��ʱ�����ʱ����㷽��: Tout = ((arr + 1) * (psc + 1)) / Ft us.
 *              Ft=��ʱ������Ƶ��,��λ:Mhz
 *
 * @param       arr: �Զ���װֵ��
 * @param       psc: ʱ��Ԥ��Ƶ��
 * @retval      ��
 */
void gtim_timx_int_init(uint16_t arr, uint16_t psc)
{
    GTIM_TIMX_INT_CLK_ENABLE(); /* ʹ��TIMxʱ�� */

    g_timx_handle.Instance = GTIM_TIMX_INT;                     /* ͨ�ö�ʱ��x */
    g_timx_handle.Init.Prescaler = psc;                         /* ��Ƶ */
    g_timx_handle.Init.CounterMode = TIM_COUNTERMODE_UP;        /* ���ϼ����� */
    g_timx_handle.Init.Period = arr;                            /* �Զ�װ��ֵ */
    g_timx_handle.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;  /* ʱ�ӷ�Ƶ���� */
    HAL_TIM_Base_Init(&g_timx_handle);

    HAL_NVIC_SetPriority(GTIM_TIMX_INT_IRQn, 1, 3);             /* �����ж����ȼ�����ռ���ȼ�1�������ȼ�3 */
    HAL_NVIC_EnableIRQ(GTIM_TIMX_INT_IRQn);                     /* ����ITMx�ж� */

    HAL_TIM_Base_Start_IT(&g_timx_handle);                      /* ʹ�ܶ�ʱ��x�Ͷ�ʱ��x�����ж� */
}

/**
 * @brief       ��ʱ���жϷ�����
 * @param       ��
 * @retval      ��
 */
void GTIM_TIMX_INT_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&g_timx_handle);
}

