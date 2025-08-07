#ifndef __ADN8833_H
#define __ADN8833_H


#include "./SYSTEM/sys/sys.h"


/******************************************************************************************/
/* 引脚 定义 */

#define ADN8833_EN_GPIO_PORT                  GPIOA
#define ADN8833_EN_GPIO_PIN                   GPIO_PIN_0
#define ADN8833_EN_GPIO_CLK_ENABLE()          do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)             /* PA口时钟使能 */


#define ADN8833_EN(x)   do{ x ? \
                      HAL_GPIO_WritePin(ADN8833_EN_GPIO_PORT, ADN8833_EN_GPIO_PIN, GPIO_PIN_SET) : \
                      HAL_GPIO_WritePin(ADN8833_EN_GPIO_PORT, ADN8833_EN_GPIO_PIN, GPIO_PIN_RESET); \
                  }while(0)      /* LED0翻转 */

#define ADN8833_EN_TOGGLE()   do{ HAL_GPIO_TogglePin(ADN8833_EN_GPIO_PORT, ADN8833_EN_GPIO_PIN); }while(0)        
				  
void ADN8833_init(void);

#endif
