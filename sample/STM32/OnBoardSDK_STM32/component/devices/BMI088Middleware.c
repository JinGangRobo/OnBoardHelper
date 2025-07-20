#include "BMI088Middleware.h"

/**
 * @brief  Initialize BMI088 GPIO pins
 * @param  None
 * @retval None
 */
void
BMI088_GPIO_init(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;

  /* Enable GPIO clocks */
  RCC_AHB1PeriphClockCmd(BMI088_ACCEL_CS_GPIO_CLK, ENABLE);
  RCC_AHB1PeriphClockCmd(BMI088_GYRO_CS_GPIO_CLK, ENABLE);
  RCC_AHB1PeriphClockCmd(BMI088_SPI_GPIO_CLK, ENABLE);
  RCC_AHB1PeriphClockCmd(BMI088_MOSI_GPIO_CLK, ENABLE);

  /* Configure CS pins as output push-pull */
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;

  /* Accelerometer CS pin */
  GPIO_InitStructure.GPIO_Pin = BMI088_ACCEL_CS_GPIO_PIN;
  GPIO_Init(BMI088_ACCEL_CS_GPIO_PORT, &GPIO_InitStructure);

  /* Gyroscope CS pin */
  GPIO_InitStructure.GPIO_Pin = BMI088_GYRO_CS_GPIO_PIN;
  GPIO_Init(BMI088_GYRO_CS_GPIO_PORT, &GPIO_InitStructure);

  /* Set CS pins high (inactive) */
  BMI088_ACCEL_NS_H();
  BMI088_GYRO_NS_H();
}

/**
 * @brief  Initialize BMI088 SPI communication
 * @param  None
 * @retval None
 */
void
BMI088_com_init(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
  SPI_InitTypeDef  SPI_InitStructure;

  /* Enable SPI clock */
  RCC_APB2PeriphClockCmd(BMI088_SPI_CLK, ENABLE);

  /* Configure SPI pins as alternate function */
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;

  /* SCK and MISO pins */
  GPIO_InitStructure.GPIO_Pin = BMI088_SCK_GPIO_PIN | BMI088_MISO_GPIO_PIN;
  GPIO_Init(BMI088_SPI_GPIO_PORT, &GPIO_InitStructure);

  /* MOSI pin */
  GPIO_InitStructure.GPIO_Pin = BMI088_MOSI_GPIO_PIN;
  GPIO_Init(BMI088_MOSI_GPIO_PORT, &GPIO_InitStructure);

  /* Connect SPI pins to AF */
  GPIO_PinAFConfig(
    BMI088_SPI_GPIO_PORT, BMI088_SPI_SCK_PIN_SOURCE, BMI088_SPI_SCK_GPIO_AF);
  GPIO_PinAFConfig(
    BMI088_SPI_GPIO_PORT, BMI088_SPI_MISO_PIN_SOURCE, BMI088_SPI_MISO_GPIO_AF);
  GPIO_PinAFConfig(
    BMI088_MOSI_GPIO_PORT, BMI088_SPI_MOSI_PIN_SOURCE, BMI088_SPI_MOSI_GPIO_AF);

  /* SPI configuration */
  SPI_InitStructure.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
  SPI_InitStructure.SPI_Mode              = SPI_Mode_Master;
  SPI_InitStructure.SPI_DataSize          = SPI_DataSize_8b;
  SPI_InitStructure.SPI_CPOL              = SPI_CPOL_High;
  SPI_InitStructure.SPI_CPHA              = SPI_CPHA_2Edge;
  SPI_InitStructure.SPI_NSS               = SPI_NSS_Soft;
  SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8;
  SPI_InitStructure.SPI_FirstBit          = SPI_FirstBit_MSB;
  SPI_InitStructure.SPI_CRCPolynomial     = 7;

  SPI_Init(BMI088_SPI, &SPI_InitStructure);

  /* Enable SPI */
  SPI_Cmd(BMI088_SPI, ENABLE);
}

/**
 * @brief  Send and receive one byte via SPI
 * @param  txdata: Data to transmit
 * @retval Received data
 */
uint8_t
BMI088_read_write_byte(uint8_t txdata)
{
  uint8_t retry = 0;

  /* Wait until transmit buffer is empty */
  while (SPI_I2S_GetFlagStatus(BMI088_SPI, SPI_I2S_FLAG_TXE) == RESET)
  {
    retry++;
    if (retry > 200)
      return 0;
  }

  /* Send byte */
  SPI_I2S_SendData(BMI088_SPI, txdata);
  retry = 0;

  /* Wait until receive buffer is not empty */
  while (SPI_I2S_GetFlagStatus(BMI088_SPI, SPI_I2S_FLAG_RXNE) == RESET)
  {
    retry++;
    if (retry > 200)
      return 0;
  }

  /* Return received byte */
  return SPI_I2S_ReceiveData(BMI088_SPI);
}

/**
 * @brief  Millisecond delay function
 * @param  ms: Number of milliseconds to delay
 * @retval None
 */
void
BMI088_delay_ms(uint16_t ms)
{
  uint32_t i;
  for (i = 0; i < ms; i++)
  {
    BMI088_delay_us(1000);
  }
}

/**
 * @brief  Microsecond delay function (approximate)
 * @param  us: Number of microseconds to delay
 * @retval None
 * @note   This function assumes system clock is 168MHz
 */
void
BMI088_delay_us(uint16_t us)
{
  uint32_t delay = (SystemCoreClock / 4 / 1000000) * us;
  while (delay--)
  {
    __NOP();
  }
}
