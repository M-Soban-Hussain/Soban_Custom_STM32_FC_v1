/*
 * BMP180.h
 *
 *  Created on: Mar 11, 2022
 *      Author: hussamaldean
 */

#ifndef BMP180_H_
#define BMP180_H_
#include "stdio.h"
#include "stm32f4xx_hal.h"


typedef enum
	{
	OSS0=0,
	OSS1=1,
	OSS2=2,
	OSS3=3
	}OSS;

	typedef struct
	{
	    float temperature;
	    float pressure;
	} BMP180Sensor_t;
void BMP180_init();

void update_BMP180(OSS OSS);
float get_temperature(void);
float get_pressure(void);

#endif /* BMP180_H_ */
