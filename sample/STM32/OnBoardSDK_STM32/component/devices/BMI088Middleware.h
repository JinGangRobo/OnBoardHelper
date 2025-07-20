#ifndef BMI088MIDDLEWARE_H
#define BMI088MIDDLEWARE_H

#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_spi.h"

/* Data type definitions */
typedef float         fp32;
typedef unsigned char bool_t;

#define MPU6500_TEMP_PWM_MAX 5000

/* BMI088 Pin definitions */
#define BMI088_ACCEL_CS_GPIO_PORT GPIOA
#define BMI088_ACCEL_CS_GPIO_PIN GPIO_Pin_4
#define BMI088_ACCEL_CS_GPIO_CLK RCC_AHB1Periph_GPIOA

#define BMI088_GYRO_CS_GPIO_PORT GPIOB
#define BMI088_GYRO_CS_GPIO_PIN GPIO_Pin_0
#define BMI088_GYRO_CS_GPIO_CLK RCC_AHB1Periph_GPIOB

#define BMI088_SPI_GPIO_PORT GPIOB
#define BMI088_SCK_GPIO_PIN GPIO_Pin_3
#define BMI088_MISO_GPIO_PIN GPIO_Pin_4
#define BMI088_SPI_GPIO_CLK RCC_AHB1Periph_GPIOB

#define BMI088_MOSI_GPIO_PORT GPIOA
#define BMI088_MOSI_GPIO_PIN GPIO_Pin_7
#define BMI088_MOSI_GPIO_CLK RCC_AHB1Periph_GPIOA

#define BMI088_SPI SPI1
#define BMI088_SPI_CLK RCC_APB2Periph_SPI1

/* SPI GPIO Alternative Function */
#define BMI088_SPI_SCK_GPIO_AF GPIO_AF_SPI1
#define BMI088_SPI_MISO_GPIO_AF GPIO_AF_SPI1
#define BMI088_SPI_MOSI_GPIO_AF GPIO_AF_SPI1

/* SPI GPIO Pin Source */
#define BMI088_SPI_SCK_PIN_SOURCE GPIO_PinSource3
#define BMI088_SPI_MISO_PIN_SOURCE GPIO_PinSource4
#define BMI088_SPI_MOSI_PIN_SOURCE GPIO_PinSource7

/* BMI088 CS pin control macros */
#define BMI088_ACCEL_NS_L()                                                    \
  GPIO_ResetBits(BMI088_ACCEL_CS_GPIO_PORT, BMI088_ACCEL_CS_GPIO_PIN)
#define BMI088_ACCEL_NS_H()                                                    \
  GPIO_SetBits(BMI088_ACCEL_CS_GPIO_PORT, BMI088_ACCEL_CS_GPIO_PIN)
#define BMI088_GYRO_NS_L()                                                     \
  GPIO_ResetBits(BMI088_GYRO_CS_GPIO_PORT, BMI088_GYRO_CS_GPIO_PIN)
#define BMI088_GYRO_NS_H()                                                     \
  GPIO_SetBits(BMI088_GYRO_CS_GPIO_PORT, BMI088_GYRO_CS_GPIO_PIN)

/* Function declarations */
void
BMI088_GPIO_init(void);
void
BMI088_com_init(void);
void
heater_timer_init(void);
uint8_t
BMI088_read_write_byte(uint8_t txdata);
void
BMI088_delay_ms(uint16_t ms);
void
BMI088_delay_us(uint16_t us);
void
heater_pwm_set(uint16_t pwm);

#endif
