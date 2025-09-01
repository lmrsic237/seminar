#include "app_goal_counter.h"
#include <stdio.h>
#include "stm32f4xx_hal.h"
#include "main.h"


MotionSensor_HandleTypeDef home_sensor;
MotionSensor_HandleTypeDef away_sensor;
LCD_I2C_t lcd;
Buzzer_HandleTypeDef buzzer;


static uint8_t home_goals = 0;
static uint8_t away_goals = 0;


static void update_display(void);

void app_init(I2C_HandleTypeDef *hi2c, TIM_HandleTypeDef *htim)
{
    home_sensor.port = MOTION_SENSOR_HOME_GPIO_Port;
    home_sensor.pin = MOTION_SENSOR_HOME_Pin;

    away_sensor.port = MOTION_SENSOR_AWAY_GPIO_Port;
    away_sensor.pin = MOTION_SENSOR_AWAY_Pin;


    LCD_Init(&lcd, hi2c, 0x27, 16, 2);
    LCD_Backlight(&lcd, 1);
    LCD_Clear(&lcd);


    buzzer.htim = htim;
    buzzer.channel = TIM_CHANNEL_1;


    motion_sensor_init(&home_sensor);
    motion_sensor_init(&away_sensor);
    buzzer_init(&buzzer);


    LCD_SetCursor(&lcd, 0, 0);
    LCD_SendString(&lcd, "HOME: 0");
    LCD_SetCursor(&lcd, 0, 1);
    LCD_SendString(&lcd, "AWAY: 0");
}

void app_loop(void)
{

    if (motion_sensor_read(&home_sensor))
    {
        HAL_Delay(1000);
        if (motion_sensor_read(&home_sensor))
        {
            home_goals = (home_goals + 1) % 10;
            update_display();

            if (home_goals == 0)
            {

                buzzer_on(&buzzer, 1000, 500);
                away_goals = 0;
            }
            else
                buzzer_on(&buzzer, 500, 200);
        }
    }


    if (motion_sensor_read(&away_sensor))
    {
        HAL_Delay(1000);
        if (motion_sensor_read(&away_sensor))
        {
            away_goals = (away_goals + 1) % 10;
            update_display();

            if (away_goals == 0)
            {
                buzzer_on(&buzzer, 1000, 500);
                home_goals = 0;
            }
            else
                buzzer_on(&buzzer, 500, 200);
        }
    }

    HAL_Delay(10);
}

static void update_display(void)
{
    char buffer[16];


    LCD_SetCursor(&lcd, 6, 0);
    sprintf(buffer, "%d", home_goals);
    LCD_SendString(&lcd, buffer);


    LCD_SetCursor(&lcd, 6, 1);
    sprintf(buffer, "%d", away_goals);
    LCD_SendString(&lcd, buffer);
}
