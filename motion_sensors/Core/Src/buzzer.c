#include "buzzer.h"
#include "stm32f4xx_hal.h"

/**
 * @brief  Initializes the buzzer timer channel
 * @param  buzzer: Pointer to buzzer handle
 * @retval None
 */
void buzzer_init(Buzzer_HandleTypeDef *buzzer)
{

    HAL_TIM_PWM_Stop(buzzer->htim, buzzer->channel);
}

/**
 * @brief  Turns on the buzzer with specific frequency and duration
 * @param  buzzer: Pointer to buzzer handle
 * @param  frequency: Desired sound frequency in Hz
 * @param  duration: Sound duration in milliseconds
 * @retval None
 */
void buzzer_on(Buzzer_HandleTypeDef *buzzer, uint32_t frequency, uint32_t duration)
{

    uint32_t timer_clock = HAL_RCC_GetPCLK1Freq() * 2;
    uint32_t prescaler = (timer_clock / (frequency * 100)) - 1;
    uint32_t period = 100 - 1;


    HAL_TIM_PWM_Stop(buzzer->htim, buzzer->channel);


    buzzer->htim->Instance->PSC = prescaler;
    buzzer->htim->Instance->ARR = period;
    buzzer->htim->Instance->CCR1 = period / 2; // 50% duty


    HAL_TIM_PWM_Start(buzzer->htim, buzzer->channel);


    if (duration > 0)
    {
        HAL_Delay(duration);
        HAL_TIM_PWM_Stop(buzzer->htim, buzzer->channel);
    }
}

/**
 * @brief  Turns off the buzzer
 * @param  buzzer: Pointer to buzzer handle
 * @retval None
 */
void buzzer_off(Buzzer_HandleTypeDef *buzzer)
{
    HAL_TIM_PWM_Stop(buzzer->htim, buzzer->channel);
}
