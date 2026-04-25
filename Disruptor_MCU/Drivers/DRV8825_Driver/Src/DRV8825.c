/*
 * DRV8825.c
 *
 *  Created on: Apr 4, 2026
 *      Author: Lucas Di Sarra
 */

#include <DRV8825.h>

void DRV8825_Initialize(DRV8825_HandleTypeDef* drv) {
	DRV8825_SetEnabled(drv, 1);
	DRV8825_Stop(drv);
}

void DRV8825_Stop(DRV8825_HandleTypeDef* drv) {
	drv->control_mode = 0;

	// Stop the wave, DRV will hold the motor position
	HAL_TIM_PWM_Stop_IT(drv->ctrl_step_htim, drv->ctrl_step_channel);
	// This fixes a bug in the HAL drivers, disables interripts on timer overflow
	__HAL_TIM_DISABLE_IT(drv->ctrl_step_htim, TIM_IT_UPDATE);
	// Update state variables
	drv->freq_current = 0;
	drv->freq_desired = 0;
	//drv->steps_desired = drv->steps_current;
}

void DRV8825_SetEnabled(DRV8825_HandleTypeDef* drv, uint8_t enabled) {
	HAL_GPIO_WritePin(drv->ctrl_en_port, drv->ctrl_en_pin, !enabled);
}

void DRV8825_SetMicrosteps(DRV8825_HandleTypeDef* drv, uint8_t MS2, uint8_t MS1, uint8_t MS0) {
	HAL_GPIO_WritePin(drv->ctrl_ms2_port, drv->ctrl_ms2_pin, MS2);
	HAL_GPIO_WritePin(drv->ctrl_ms1_port, drv->ctrl_ms1_pin, MS1);
	HAL_GPIO_WritePin(drv->ctrl_ms0_port, drv->ctrl_ms0_pin, MS0);

	if (!MS2 && !MS1 && !MS0) {
		drv->ratio_angle_steps = DRV8825_ANGLE_STEPS_RATIO_01;
		drv->ratio_steps_angle = DRV8825_STEPS_ANGLE_RATIO_01;
	}
	else if (!MS2 && !MS1 && MS0) {
		drv->ratio_angle_steps = DRV8825_ANGLE_STEPS_RATIO_02;
		drv->ratio_steps_angle = DRV8825_STEPS_ANGLE_RATIO_02;
	}
	else if (!MS2 && MS1 && !MS0) {
		drv->ratio_angle_steps = DRV8825_ANGLE_STEPS_RATIO_04;
		drv->ratio_steps_angle = DRV8825_STEPS_ANGLE_RATIO_04;
	}
	else if (!MS2 && MS1 && MS0) {
		drv->ratio_angle_steps = DRV8825_ANGLE_STEPS_RATIO_08;
		drv->ratio_steps_angle = DRV8825_STEPS_ANGLE_RATIO_08;
	}
	else if (MS2 && !MS1 && !MS0) {
		drv->ratio_angle_steps = DRV8825_ANGLE_STEPS_RATIO_16;
		drv->ratio_steps_angle = DRV8825_STEPS_ANGLE_RATIO_16;
	}
	else {
		drv->ratio_angle_steps = DRV8825_ANGLE_STEPS_RATIO_32;
		drv->ratio_steps_angle = DRV8825_STEPS_ANGLE_RATIO_32;
	}
}

void DRV8825_SetFrequency(DRV8825_HandleTypeDef* drv, float freq) {
	// Restart the wave output
	if (drv->control_mode == 0) {
		HAL_TIM_PWM_Start_IT(drv->ctrl_step_htim, drv->ctrl_step_channel);
		// This fixes a bug in the HAL drivers, enables interripts on timer overflow
		__HAL_TIM_ENABLE_IT(drv->ctrl_step_htim, TIM_IT_UPDATE);
	}
	// Set control mode
	if (drv->control_mode != 2)
		drv->control_mode = 2;

	drv->freq_desired = freq;
}

// ANGLE IS IN ROTATIONS (1 = 2PI RADS = 360 DEG)
void DRV8825_SetAngle(DRV8825_HandleTypeDef* drv, float angle) {
	DRV8825_SetSteps(drv, angle * drv->ratio_angle_steps);
}

// ANGLE IS IN ROTATIONS (1 = 2PI RADS = 360 DEG)
void DRV8825_IncrementAngle(DRV8825_HandleTypeDef* drv, float angle) {
	DRV8825_SetAngle(drv, drv->angle_current + angle);
}

void DRV8825_SetSteps(DRV8825_HandleTypeDef* drv, int32_t steps) {
	// Restart the wave output
	if (drv->control_mode == 0) {
		HAL_TIM_PWM_Start_IT(drv->ctrl_step_htim, drv->ctrl_step_channel);
		// This fixes a bug in the HAL drivers, enables interripts on timer overflow
		__HAL_TIM_ENABLE_IT(drv->ctrl_step_htim, TIM_IT_UPDATE);
	}
	// Set control mode
	if (drv->control_mode != 1)
		drv->control_mode = 1;

	drv->steps_desired = steps;
}

void DRV8825_IncrementSteps(DRV8825_HandleTypeDef* drv, int32_t steps) {
	DRV8825_SetSteps(drv, drv->steps_current + steps);
}

void DRV8825_CheckLimits(DRV8825_HandleTypeDef* drv) {
	// Check the state of the switches
	drv->limit1_state = !HAL_GPIO_ReadPin(drv->ctrl_limit1_port, drv->ctrl_limit1_pin);
	drv->limit2_state = !HAL_GPIO_ReadPin(drv->ctrl_limit2_port, drv->ctrl_limit2_pin);

	uint8_t dir = (drv->freq_current < 0) == drv->direction_master;
	if (dir && drv->limit1_state)
		DRV8825_Stop(drv);
	else if (!dir && drv->limit2_state)
		DRV8825_Stop(drv);
}

uint16_t Helper_FrequencyToPeriod(DRV8825_HandleTypeDef* drv, float freq) {
	return (uint16_t)((1.0f / freq) * 10000000.0f) - 1;
}

void DRV8825_UpdateTick(DRV8825_HandleTypeDef* drv, uint16_t millis) {
	// Exit the loop if the motor is stopped
	if (drv->control_mode == 0)
		return;

	// Check the state of the switches
	DRV8825_CheckLimits(drv);

	// STEP CONTROL MODE
	if (drv->control_mode == 1) {
		int32_t steps_to_target = drv->steps_desired - drv->steps_current;
		// TODO: Make a DRV var for steps/frequencydecrement
		float dir = (steps_to_target > 0) - (steps_to_target < 0);
		drv->freq_desired = (steps_to_target * 3) + drv->freq_min * dir;
	}

	// FREQUENCY CONTROL
	// This is used by step control mode as well
	float maxctrl = ((float)millis/1000.0f) * drv->freq_delta_max;
	if (drv->freq_desired - drv->freq_current > 0) {
		// Increasing
		if (drv->freq_desired < drv->freq_current + maxctrl)
			drv->freq_current = drv->freq_desired;
		else
			drv->freq_current += maxctrl;
	} else {
		// Decreasing
		if (drv->freq_desired > drv->freq_current - maxctrl)
			drv->freq_current = drv->freq_desired;
		else
			drv->freq_current -= maxctrl;
	}

	// Clamp the frequency
	if (drv->freq_current >= 0) {
		if (drv->freq_current > drv->freq_max)
			drv->freq_current = drv->freq_max;
		if (drv->freq_current < drv->freq_min)
			drv->freq_current = drv->freq_min;
	} else {
		if (drv->freq_current < -drv->freq_max)
			drv->freq_current = -drv->freq_max;
		if (drv->freq_current > -drv->freq_min)
			drv->freq_current = -drv->freq_min;
	}

	uint8_t dir = (drv->freq_current < 0) == drv->direction_master;
	HAL_GPIO_WritePin(drv->ctrl_dir_port, drv->ctrl_dir_pin, dir);

	if (dir && drv->limit1_state)
		DRV8825_Stop(drv);
	else if (!dir && drv->limit2_state)
		DRV8825_Stop(drv);
	else
		drv->ctrl_step_htim->Instance->ARR = Helper_FrequencyToPeriod(drv, fabsf(drv->freq_current));
}
