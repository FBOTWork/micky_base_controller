#include "main.h"

extern PCD_HandleTypeDef hpcd_USB_FS;

void NMI_Handler(void) { while (1) {} }
void HardFault_Handler(void) { Error_Handler(); }
void MemManage_Handler(void) { Error_Handler(); }
void BusFault_Handler(void) { Error_Handler(); }
void UsageFault_Handler(void) { Error_Handler(); }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
  HAL_IncTick();
  Controle_Tick_1kHz();   /* rampas, emergencia, LED (prioridade mais baixa) */
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
  HAL_PCD_IRQHandler(&hpcd_USB_FS);
}

/* 50 kHz, prioridade 0: so pulsos. Sem HAL_TIM_IRQHandler (economiza ciclos a cada 20 us). */
void TIM3_IRQHandler(void)
{
  if (TIM3->SR & TIM_SR_UIF) Passos_ISR();
}
