/*
 * DRV8825.h
 *
 *  Created on: Apr 4, 2026
 *      Author: Lucas Di Sarra
 */

#ifndef DRV8825_DRIVER_INC_DRV8825_H_
#define DRV8825_DRIVER_INC_DRV8825_H_

#include "stm32h7xx_hal.h"
#include "stdint.h"

#define DRV8825_FREQ_DELTA 100000
#define DRV8825_FREQ_MIN 160
#define DRV8825_FREQ_MAX 35000

#define DRV8825_ANGLE_STEPS_RATIO_01 200.0f
#define DRV8825_STEPS_ANGLE_RATIO_01 0.005f

#define DRV8825_ANGLE_STEPS_RATIO_02 400.0f
#define DRV8825_STEPS_ANGLE_RATIO_02 0.0025f

#define DRV8825_ANGLE_STEPS_RATIO_04 800.0f
#define DRV8825_STEPS_ANGLE_RATIO_04 0.00125f

#define DRV8825_ANGLE_STEPS_RATIO_08 1600.0f
#define DRV8825_STEPS_ANGLE_RATIO_08 0.000625f

#define DRV8825_ANGLE_STEPS_RATIO_16 3200.0f
#define DRV8825_STEPS_ANGLE_RATIO_16 0.0003125f

#define DRV8825_ANGLE_STEPS_RATIO_32 6400.0f
#define DRV8825_STEPS_ANGLE_RATIO_32 0.00015625f

#define DRV8825_TIME_DEBOUNCE 5

// QUATERNION
// ------------------------------------------------------------------------------------

typedef struct {

	// HARDWARE POINTERS

	GPIO_TypeDef *ctrl_en_port;		// Enable GPIO

	uint16_t ctrl_en_pin;

	GPIO_TypeDef *ctrl_dir_port;	// direction GPIO

	uint16_t ctrl_dir_pin;

	GPIO_TypeDef *ctrl_ms2_port;	// MS2 GPIO

	uint16_t ctrl_ms2_pin;

	GPIO_TypeDef *ctrl_ms1_port;	// MS1 GPIO

	uint16_t ctrl_ms1_pin;

	GPIO_TypeDef *ctrl_ms0_port;	// MS0 GPIO

	uint16_t ctrl_ms0_pin;

	TIM_HandleTypeDef *ctrl_step_htim;	// Step PWM timer Handle

	uint32_t ctrl_step_channel;

	GPIO_TypeDef *ctrl_limit1_port;		// Limit Switch 1 GPIO

	uint16_t ctrl_limit1_pin;

	GPIO_TypeDef *ctrl_limit2_port;		// Limit Switch 2 GPIO

	uint16_t ctrl_limit2_pin;

	// VARIABLES

	volatile uint8_t control_mode; 	// 0 = HOLDING, 1 = STEP CONTROL, 2 = FREQ CONTROL

	uint8_t direction_master;		// Master direction XOR, if the motor is moving in the wrong direcion flip this bit

	float freq_current;		// current frequency of the motor (READ ONLY)

	float freq_desired;		// desired frequency of the motor, beholdent to freq_delta

	float freq_min;			// minimum frequency of the motor

	float freq_max;			// maximum frequency of the motor

	float freq_delta_max;	// maximum frequency change per second

	volatile int32_t steps_current;	// current number of steps (UPDATED IN TIM ISR)

	int32_t steps_desired;	// desired number of steps

	float ratio_angle_steps; // number of steps in one rotation

	float ratio_steps_angle; // number of rotations in one step

	float angle_current;	// current angle of the motor (READ ONLY)

	volatile uint8_t limit1_state;	// State of limit switch 1

	volatile uint8_t limit2_state;	// State of limit switch 2

	volatile uint32_t time_debounce; 	// Previous time the limit was hit, used for debouncing

} DRV8825_HandleTypeDef;

void DRV8825_Initialize(DRV8825_HandleTypeDef* drv);
void DRV8825_Stop(DRV8825_HandleTypeDef* drv);
void DRV8825_SetEnabled(DRV8825_HandleTypeDef* drv, uint8_t enabled);

void DRV8825_SetMicrosteps(DRV8825_HandleTypeDef* drv, uint8_t MS2, uint8_t MS1, uint8_t MS0);
void DRV8825_SetFrequency(DRV8825_HandleTypeDef* drv, float freq);
void DRV8825_SetAngle(DRV8825_HandleTypeDef* drv, float angle);
void DRV8825_IncrementAngle(DRV8825_HandleTypeDef* drv, float angle);
void DRV8825_SetSteps(DRV8825_HandleTypeDef* drv, int32_t steps);
void DRV8825_IncrementSteps(DRV8825_HandleTypeDef* drv, int32_t steps);

void DRV8825_CheckLimits(DRV8825_HandleTypeDef* drv);

void DRV8825_UpdateTick(DRV8825_HandleTypeDef* drv, uint16_t millis);

#endif /* DRV8825_DRIVER_INC_DRV8825_H_ */
