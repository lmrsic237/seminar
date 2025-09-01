#include "motion_sensor.h"
#include "stm32f4xx_hal.h"

/**
  * @brief  Initializes the motion sensor GPIO pin
  * @param  sensor: Pointer to motion sensor handle
  * @retval None
  */
void motion_sensor_init(MotionSensor_HandleTypeDef *sensor)
{

}

/**
  * @brief  Reads the current state of the motion sensor
  * @param  sensor: Pointer to motion sensor handle
  * @retval 1 if motion detected, 0 otherwise
  */
uint8_t motion_sensor_read(MotionSensor_HandleTypeDef *sensor)
{
    return HAL_GPIO_ReadPin(sensor->port, sensor->pin);
}
