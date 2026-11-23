#include "main.h"

void HAL_MspInit(void)
{
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();
  /* So SWD: libera PB3/PB4 (JTAG) para os motores e mantem a gravacao pelo ST-Link.
   * Ja aplica o remap do I2C1 para PB8/PB9 na mesma escrita. */
  AFIO->MAPR = AFIO_MAPR_SWJ_CFG_JTAGDISABLE | AFIO_MAPR_I2C1_REMAP;
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  g.Mode = GPIO_MODE_AF_OD;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  if (hi2c->Instance == I2C1) {
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;   /* SCL PB8, SDA PB9 (remap) */
    HAL_GPIO_Init(GPIOB, &g);
    __HAL_RCC_I2C1_CLK_ENABLE();
  } else if (hi2c->Instance == I2C2) {
    g.Pin = GPIO_PIN_10 | GPIO_PIN_11; /* SCL PB10, SDA PB11 */
    HAL_GPIO_Init(GPIOB, &g);
    __HAL_RCC_I2C2_CLK_ENABLE();
  }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1) {
    __HAL_RCC_I2C1_CLK_DISABLE();
  } else if (hi2c->Instance == I2C2) {
    __HAL_RCC_I2C2_CLK_DISABLE();
  }
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3) {
    __HAL_RCC_TIM3_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
  }
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1) {
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = GPIO_PIN_0;                /* PB0 = ADC12_IN8 */
    g.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOB, &g);
  }
}
