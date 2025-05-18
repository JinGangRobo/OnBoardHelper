#include "comunication.h"
#include "main.h"

#define SEND_BUF_SIZE 1200

bool isACKProcessed    = false;
bool ackReceivedByUser = false;
DJI::OSDK::ACK::ErrorCode
waitForACK();
static void
   DMA_Config(DMA_Stream_TypeDef* DMA_Streamx,
              u32                 chx,
              u32                 par,
              u32                 mar,
              u16                 ndtr);
u8 Pre_data[SEND_BUF_SIZE]; // 发送数据缓冲区

static void
Ano_Usart_Config() // What the fuck is that, now unused
{
  GPIO_InitTypeDef  GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

  GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_7;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_USART1);

  USART_InitStructure.USART_BaudRate   = 500000;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits   = USART_StopBits_1;
  USART_InitStructure.USART_Parity     = USART_Parity_No;
  USART_InitStructure.USART_HardwareFlowControl =
    USART_HardwareFlowControl_None;
  USART_InitStructure.USART_Mode = USART_Mode_Tx;

  USART_Init(USART1, &USART_InitStructure);

  USART_Cmd(USART1, ENABLE);

  while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) != SET)
    ;
  DMA_Config(DMA1_Stream4, DMA_Channel_4, (u32)&USART1->DR, (u32)Pre_data, 40);
  USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);
}

static void
Usart2_Gpio_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE);

  GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_14;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
  GPIO_Init(GPIOG, &GPIO_InitStructure);

  GPIO_PinAFConfig(GPIOG, GPIO_PinSource14, GPIO_AF_USART6); // tx
  GPIO_PinAFConfig(GPIOG, GPIO_PinSource9, GPIO_AF_USART6);  // rx
}

static void
Usart3_Gpio_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

  GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10 | GPIO_Pin_11;
  GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
  GPIO_Init(GPIOC, &GPIO_InitStructure);

  GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_USART3); // tx
  GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_USART3); // rx
}

// 串口二用于单片机与N3飞控通讯，与官方的串口接口相反了，官网的例程是串口三用于与N3通讯（因为自己的板子串口3用来做DBUS遥控接收了）
static void
Usart2_Config(void)
{
  Usart2_Gpio_Config();

  RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);
  USART_InitTypeDef USART_InitStructure;

  USART_InitStructure.USART_BaudRate   = 230400;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits   = USART_StopBits_1;
  USART_InitStructure.USART_Parity     = USART_Parity_No;
  USART_InitStructure.USART_HardwareFlowControl =
    USART_HardwareFlowControl_None;
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

  USART_Init(USART6, &USART_InitStructure);
  USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);

  USART_Cmd(USART6, ENABLE);

  while (USART_GetFlagStatus(USART6, USART_FLAG_TXE) != SET)
    ;
}

// 串口三用于与电脑通讯，方便电脑查看SDK状态，出错会发具体信息到电脑端，方便找出问题
static void
Usart3_Config(void)
{
  Usart3_Gpio_Config();

  USART_InitTypeDef USART_InitStructure;
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

  USART_InitStructure.USART_BaudRate   = 115200;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits   = USART_StopBits_1;
  USART_InitStructure.USART_Parity     = USART_Parity_No;
  USART_InitStructure.USART_HardwareFlowControl =
    USART_HardwareFlowControl_None;
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

  USART_Init(USART3, &USART_InitStructure);
  USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

  USART_Cmd(USART3, ENABLE);
  while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) != SET)
    ;
}

void
UsartConfig()
{
  Usart2_Config();
  Usart3_Config();
  // Ano_Usart_Config();
}

#ifdef __cplusplus
extern "C"
{
#endif

  void USART6_IRQHandler(void)
  {
    if (USART_GetFlagStatus(USART6, USART_FLAG_RXNE) == SET)
    {
      USART_ClearFlag(USART6, USART_FLAG_RXNE);
      USART_ClearITPendingBit(USART6, USART_IT_RXNE);
      isACKProcessed = false;
      isFrame        = v->protocolLayer->byteHandler(USART_ReceiveData(USART6));
      if (isFrame == true)
      {
        rFrame = v->protocolLayer->getReceivedFrame();

        //! Trigger default or user defined callback
        v->processReceivedData(rFrame);

        //! Reset
        isFrame        = false;
        isACKProcessed = true;
      }
    }
    if (USART_GetFlagStatus(USART6, USART_FLAG_ORE) != RESET)
    {
      USART_ReceiveData(USART6);
      USART_ClearFlag(USART6, USART_FLAG_ORE);
    }
  }
#ifdef __cplusplus
}
#endif //__cplusplus

static void
DMA_Config(DMA_Stream_TypeDef* DMA_Streamx, u32 chx, u32 par, u32 mar, u16 ndtr)
{
  DMA_InitTypeDef DMA_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

  DMA_DeInit(DMA_Streamx);

  while (DMA_GetCmdStatus(DMA_Streamx) != DISABLE)
  {
  }

  DMA_InitStructure.DMA_Channel            = chx;
  DMA_InitStructure.DMA_PeripheralBaseAddr = par;
  DMA_InitStructure.DMA_Memory0BaseAddr    = mar;
  DMA_InitStructure.DMA_DIR                = DMA_DIR_MemoryToPeripheral;
  DMA_InitStructure.DMA_BufferSize         = ndtr;
  DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
  DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;
  DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
  DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
  DMA_InitStructure.DMA_Mode               = DMA_Mode_Normal;
  DMA_InitStructure.DMA_Priority           = DMA_Priority_Medium;
  DMA_InitStructure.DMA_FIFOMode           = DMA_FIFOMode_Disable;
  DMA_InitStructure.DMA_FIFOThreshold      = DMA_FIFOThreshold_Full;
  DMA_InitStructure.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
  DMA_InitStructure.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
  DMA_Init(DMA_Streamx, &DMA_InitStructure);
}

void
DMA1_Enable(DMA_Stream_TypeDef* DMA_Streamx, u16 ndtr)
{

  DMA_Cmd(DMA_Streamx, DISABLE);

  while (DMA_GetCmdStatus(DMA_Streamx) != DISABLE)
  {
  }

  DMA_SetCurrDataCounter(DMA_Streamx, ndtr);

  DMA_Cmd(DMA_Streamx, ENABLE);
}
