#ifndef BMI088DRIVER_H
#define BMI088DRIVER_H

#include "BMI088Middleware.h"
#include "BMI088reg.h"

/* BMI088 Communication Interface Selection */
#define BMI088_USE_SPI
// #define BMI088_USE_IIC

/* External variables */
extern fp32 BMI088_ACCEL_SEN;
extern fp32 BMI088_GYRO_SEN;

/* Function declarations */
uint8_t
BMI088_init(void);
bool_t
bmi088_accel_init(void);
bool_t
bmi088_gyro_init(void);
void
BMI088_read(fp32 gyro[3], fp32 accel[3], fp32* temperate);
fp32
BMI088_read_temperature();
void
BMI088_read_gyro(fp32 gyro[3]);

#endif
