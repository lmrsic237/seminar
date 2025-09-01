#ifndef _MOTION_SENSOR_H
#define _MOTION_SENSOR_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

/**
 * @brief Structure to hold motion sensor instance information
 */
typedef struct
{
    GPIO_TypeDef *port;  // GPIO port for motion sensor
    uint16_t pin;        // GPIO pin for motion sensor        
} MotionSensor_HandleTypeDef;

/**
 * @brief Initializes the motion sensor.
 * @param sensor: Pointer to the motion sensor handle
 */
void motion_sensor_init(MotionSensor_HandleTypeDef *sensor);

/**
 * @brief Reads the state of the motion sensor.
 * @param sensor: Pointer to the motion sensor handle
 * @return 1 if motion is detected, 0 otherwise
 */
uint8_t motion_sensor_read(MotionSensor_HandleTypeDef *sensor);

#endif // _MOTION_SENSOR_H