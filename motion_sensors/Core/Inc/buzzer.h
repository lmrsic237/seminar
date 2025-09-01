#ifndef _BUZZER_H_
#define _BUZZER_H_

#include <stdint.h>
#include "stm32f4xx_hal.h"

/**
 * @brief Structure to hold buzzer instance information
 */
typedef struct
{
    // timer channel for buzzer control
    TIM_HandleTypeDef *htim; // Timer handle for buzzer control
    uint32_t channel;        // Timer channel for buzzer control
} Buzzer_HandleTypeDef;

/**
 * @brief Initializes the buzzer.
 * @param buzzer: Pointer to the buzzer handle
 */
void buzzer_init(Buzzer_HandleTypeDef *buzzer);

/**
 * @brief Turns on the buzzer.
 * @param buzzer: Pointer to the buzzer handle
 */
void buzzer_on(Buzzer_HandleTypeDef *buzzer, uint32_t frequency, uint32_t duration);

/**
 * @brief Turns off the buzzer.
 * @param buzzer: Pointer to the buzzer handle
 */
void buzzer_off(Buzzer_HandleTypeDef *buzzer);

#endif // _BUZZER_H_
