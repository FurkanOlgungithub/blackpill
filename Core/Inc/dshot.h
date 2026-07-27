#ifndef DSHOT_H
#define DSHOT_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

/* 
 * 6 Motor DShot300 Configuration for STM32F401 Black Pill
 * MOTOR_0: PA0 (TIM2_CH1)
 * MOTOR_1: PA1 (TIM2_CH2)
 * MOTOR_2: PB0 (TIM3_CH3)
 * MOTOR_3: PB1 (TIM3_CH4)
 * MOTOR_4: PA9 (TIM1_CH2)
 * MOTOR_5: PA8 (TIM1_CH1)
 */

extern volatile uint16_t dshot_target_m0;
extern volatile uint16_t dshot_target_m1;
extern volatile uint16_t dshot_target_m2;
extern volatile uint16_t dshot_target_m3;
extern volatile uint16_t dshot_target_m4;
extern volatile uint16_t dshot_target_m5;

extern volatile uint32_t dshot_erpm_m0;
extern volatile uint32_t dshot_erpm_m1;
extern volatile uint32_t dshot_erpm_m2;
extern volatile uint32_t dshot_erpm_m3;
extern volatile uint32_t dshot_erpm_m4;
extern volatile uint32_t dshot_erpm_m5;

extern volatile uint32_t dshot_telemetry_errors;

void DSHOT_Init(void);
void DSHOT_Write(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4, uint16_t m5);
void DSHOT_Set_Targets(uint16_t m0, uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4, uint16_t m5);
void DShot_DisarmAll(void);
void DSHOT_Update_Task(void const * argument);

#endif
