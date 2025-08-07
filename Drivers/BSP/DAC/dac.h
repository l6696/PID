/**
 ****************************************************************************************************
 * @file        dac.h
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.0
 * @date        2020-04-24
 * @brief       DAC 驱动代码
 * @license     Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
 ****************************************************************************************************
 * @attention
 *
 * 实验平台:正点原子 MiniSTM32 V4开发板
 * 在线视频:www.yuanzige.com
 * 技术论坛:www.openedv.com
 * 公司网址:www.alientek.com
 * 购买地址:openedv.taobao.com
 *
 * 修改说明
 * V1.0 20200424
 * 第一次发布
 *
 ****************************************************************************************************
 */

#ifndef __DAC_H
#define __DAC_H

#include "./SYSTEM/sys/sys.h"

extern uint16_t g_dac_value_buf[1];    /* 发送数据缓冲区 */

void dac_init(uint8_t outx);    /* DAC通道1初始化 */ 
void dac_set_voltage(uint8_t outx, uint16_t vol);   /* 设置通道1/2输出电压 */ 

void dac_triangular_wave(uint16_t maxval, uint16_t dt, uint16_t samples, uint16_t n);

void dac_dma_wave_init(uint8_t outx, uint32_t par, uint32_t mar);

void dac_dma_wave_enable(uint8_t outx, uint16_t cndtr, uint16_t arr, uint16_t psc);

void dac_dma_value_init(uint8_t outx, uint32_t par, uint32_t mar);

void dac_dma_value_enable(uint8_t outx, uint16_t cndtr, uint16_t arr, uint16_t psc);

void dac_value_voltage_set(uint16_t vol);

#endif

















