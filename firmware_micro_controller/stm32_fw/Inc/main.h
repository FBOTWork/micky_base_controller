#ifndef MAIN_H
#define MAIN_H

#include "stm32f1xx_hal.h"

void Error_Handler(void);
void Passos_ISR(void);
void Controle_Tick_1kHz(void);

#endif
