
#include "./BSP/ADN8833/ADN8833.h"


void ADN8833_init(void)
{
	GPIO_InitTypeDef gpio_init_struct;
	
	ADN8833_EN_GPIO_CLK_ENABLE();
   
    gpio_init_struct.Pin = ADN8833_EN_GPIO_PIN;					/* ADN8833_EN引脚 */
    gpio_init_struct.Mode = GPIO_MODE_OUTPUT_PP;            	/* 推挽输出 */
    gpio_init_struct.Pull = GPIO_PULLUP;                    	/* 上拉 */
    
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;          	/* 高速 */
    HAL_GPIO_Init(ADN8833_EN_GPIO_PORT, &gpio_init_struct); 	/* 初始化ADN8833_EN引脚 */
	
    ADN8833_EN(1); 

}
