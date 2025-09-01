#ifndef APP_GOAL_COUNTER_H
#define APP_GOAL_COUNTER_H

#include "buzzer.h"
#include "LCD_i2c.h"
#include "motion_sensor.h"

// Public functions
void app_init(I2C_HandleTypeDef *hi2c, TIM_HandleTypeDef *htim);
void app_loop(void);

// Public handles (extern declarations)
extern MotionSensor_HandleTypeDef home_sensor;
extern MotionSensor_HandleTypeDef away_sensor;
extern LCD_I2C_t lcd;
extern Buzzer_HandleTypeDef buzzer;

#endif // APP_GOAL_COUNTER_H