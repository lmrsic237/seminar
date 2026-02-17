

#include "stm32f4xx_hal.h"
#include "main.h"

#include <stdio.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} MotionSensor_t;

static inline void MotionSensor_Init(MotionSensor_t *s)
{
    (void)s;
}

static inline uint8_t MotionSensor_Read(MotionSensor_t *s)
{
    return (uint8_t)HAL_GPIO_ReadPin(s->port, s->pin);
}

typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t channel;
} Buzzer_t;

static inline void Buzzer_Init(Buzzer_t *b)
{
    HAL_TIM_PWM_Stop(b->htim, b->channel);
}

static void Buzzer_Beep(Buzzer_t *b, uint32_t frequency_hz, uint32_t duration_ms)
{

    uint32_t timer_clock = HAL_RCC_GetPCLK1Freq() * 2U;
    uint32_t period = 100U - 1U;

    if (frequency_hz == 0U) {
        HAL_TIM_PWM_Stop(b->htim, b->channel);
        return;
    }

    uint32_t prescaler = (timer_clock / (frequency_hz * (period + 1U))) - 1U;

    HAL_TIM_PWM_Stop(b->htim, b->channel);
    b->htim->Instance->PSC  = prescaler;
    b->htim->Instance->ARR  = period;
    b->htim->Instance->CCR1 = period / 2U;

    HAL_TIM_PWM_Start(b->htim, b->channel);

    if (duration_ms > 0U) {
        HAL_Delay(duration_ms);
        HAL_TIM_PWM_Stop(b->htim, b->channel);
    }
}
typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint16_t Addr;
    uint8_t cols;
    uint8_t rows;

    uint8_t backlight;
    uint8_t displaycontrol;
} LCD_I2C_t;


#define BIT_RS           (1U << 0)
#define BIT_EN           (1U << 2)
#define LCD_BACKLIGHT    (1U << 3)
#define LCD_NOBACKLIGHT  (0U)


#define LCD_CLEARDISPLAY   0x01
#define LCD_RETURNHOME     0x02
#define LCD_ENTRYMODESET   0x04
#define LCD_DISPLAYCONTROL 0x08
#define LCD_FUNCTIONSET    0x20
#define LCD_SETDDRAMADDR   0x80
#define LCD_ENTRYLEFT           0x02
#define LCD_ENTRYSHIFTDECREMENT 0x00
#define LCD_DISPLAYON  0x04
#define LCD_DISPLAYOFF 0x00
#define LCD_CURSORON   0x02
#define LCD_CURSOROFF  0x00
#define LCD_BLINKON    0x01
#define LCD_BLINKOFF   0x00
#define LCD_8BITMODE 0x10
#define LCD_4BITMODE 0x00
#define LCD_2LINE    0x08
#define LCD_1LINE    0x00
#define LCD_5x8DOTS  0x00

static inline void LCD_DelayMs(uint32_t ms) { HAL_Delay(ms); }

static uint8_t LCD_SendNibble(LCD_I2C_t *lcd, uint8_t data, uint8_t flags);
static uint8_t LCD_SendByte(LCD_I2C_t *lcd, uint8_t data, uint8_t flags);
static inline uint8_t LCD_Command(LCD_I2C_t *lcd, uint8_t cmd) { return LCD_SendByte(lcd, cmd, 0); }

static void LCD_Init(LCD_I2C_t *lcd, I2C_HandleTypeDef *hi2c, uint8_t addr7, uint8_t cols, uint8_t rows)
{
    lcd->hi2c = hi2c;
    lcd->Addr = (uint16_t)(addr7 << 1);
    lcd->cols = cols;
    lcd->rows = rows;

    lcd->backlight = LCD_NOBACKLIGHT;
    lcd->displaycontrol = (LCD_CURSOROFF | LCD_BLINKOFF);

    LCD_DelayMs(50);
    LCD_Command(lcd, LCD_FUNCTIONSET | LCD_8BITMODE);
    LCD_DelayMs(5);
    LCD_Command(lcd, LCD_FUNCTIONSET | LCD_8BITMODE);
    LCD_DelayMs(120);
    LCD_Command(lcd, LCD_FUNCTIONSET | LCD_4BITMODE);

    LCD_Command(lcd, LCD_FUNCTIONSET | LCD_4BITMODE | LCD_5x8DOTS | LCD_2LINE);
    LCD_Command(lcd, LCD_DISPLAYCONTROL | LCD_DISPLAYOFF | LCD_CURSOROFF | LCD_BLINKOFF);

    LCD_Command(lcd, LCD_CLEARDISPLAY);
    LCD_DelayMs(2);

    LCD_Command(lcd, LCD_ENTRYMODESET | LCD_ENTRYLEFT | LCD_ENTRYSHIFTDECREMENT);
    LCD_Command(lcd, LCD_DISPLAYCONTROL | LCD_DISPLAYON | lcd->displaycontrol);
}

static void LCD_Backlight(LCD_I2C_t *lcd, uint8_t on)
{
    lcd->backlight = on ? LCD_BACKLIGHT : 0;
    (void)LCD_Command(lcd, 0);
}

static void LCD_Clear(LCD_I2C_t *lcd)
{
    LCD_Command(lcd, LCD_CLEARDISPLAY);
    LCD_DelayMs(2);
}

static void LCD_SetCursor(LCD_I2C_t *lcd, uint8_t col, uint8_t row)
{
    if (row >= lcd->rows) return;
    const uint8_t row_offsets[] = {0x00, 0x40, 0x14, 0x54};
    LCD_Command(lcd, LCD_SETDDRAMADDR | (uint8_t)(col + row_offsets[row]));
}

static void LCD_SendString(LCD_I2C_t *lcd, const char *s)
{
    while (*s) {
        (void)LCD_SendByte(lcd, (uint8_t)*s++, BIT_RS);
    }
}

static uint8_t LCD_SendByte(LCD_I2C_t *lcd, uint8_t data, uint8_t flags)
{
    if (lcd->hi2c == NULL) return 0;
    if (HAL_I2C_IsDeviceReady(lcd->hi2c, lcd->Addr, 10, HAL_MAX_DELAY) != HAL_OK) return 0;

    uint8_t hi = data & 0xF0;
    uint8_t lo = (data << 4) & 0xF0;

    if (!LCD_SendNibble(lcd, hi, flags)) return 0;
    if (!LCD_SendNibble(lcd, lo, flags)) return 0;

    LCD_DelayMs(5);
    return 1;
}

static uint8_t LCD_SendNibble(LCD_I2C_t *lcd, uint8_t data, uint8_t flags)
{
    uint8_t seq[2];
    seq[0] = (uint8_t)(data | flags | lcd->backlight | BIT_EN);
    seq[1] = (uint8_t)(data | flags | lcd->backlight);

    HAL_StatusTypeDef res = HAL_I2C_Master_Transmit(lcd->hi2c, lcd->Addr, seq, sizeof(seq), HAL_MAX_DELAY);
    return (res == HAL_OK) ? 1U : 0U;
}

static MotionSensor_t g_home;
static MotionSensor_t g_away;
static LCD_I2C_t      g_lcd;
static Buzzer_t       g_buzzer;

static uint8_t g_home_goals = 0;
static uint8_t g_away_goals = 0;

static void Display_UpdateScores(void)
{
    char buf[4];

    LCD_SetCursor(&g_lcd, 6, 0);
    snprintf(buf, sizeof(buf), "%u", (unsigned)g_home_goals);
    LCD_SendString(&g_lcd, buf);

    LCD_SetCursor(&g_lcd, 6, 1);
    snprintf(buf, sizeof(buf), "%u", (unsigned)g_away_goals);
    LCD_SendString(&g_lcd, buf);
}
static uint8_t GoalSensor_Confirmed(MotionSensor_t *s)
{
    if (!MotionSensor_Read(s)) return 0;
    HAL_Delay(1000);
    return MotionSensor_Read(s) ? 1U : 0U;
}
void App_Init(I2C_HandleTypeDef *hi2c, TIM_HandleTypeDef *htim)
{
    g_home.port = MOTION_SENSOR_HOME_GPIO_Port;
    g_home.pin  = MOTION_SENSOR_HOME_Pin;

    g_away.port = MOTION_SENSOR_AWAY_GPIO_Port;
    g_away.pin  = MOTION_SENSOR_AWAY_Pin;

    MotionSensor_Init(&g_home);
    MotionSensor_Init(&g_away);

    g_buzzer.htim    = htim;
    g_buzzer.channel = TIM_CHANNEL_1;
    Buzzer_Init(&g_buzzer);

    LCD_Init(&g_lcd, hi2c, 0x27, 16, 2);
    LCD_Backlight(&g_lcd, 1);
    LCD_Clear(&g_lcd);
    LCD_SetCursor(&g_lcd, 0, 0);
    LCD_SendString(&g_lcd, "HOME: 0");
    LCD_SetCursor(&g_lcd, 0, 1);
    LCD_SendString(&g_lcd, "AWAY: 0");
}

void App_Loop(void)
{
    if (GoalSensor_Confirmed(&g_home)) {
        g_home_goals = (uint8_t)((g_home_goals + 1U) % 10U);
        Display_UpdateScores();

        if (g_home_goals == 0U) {
            Buzzer_Beep(&g_buzzer, 1000, 500);
            g_away_goals = 0;
            Display_UpdateScores();
        } else {
            Buzzer_Beep(&g_buzzer, 500, 200);
        }
    }

    if (GoalSensor_Confirmed(&g_away)) {
        g_away_goals = (uint8_t)((g_away_goals + 1U) % 10U);
        Display_UpdateScores();

        if (g_away_goals == 0U) {
            Buzzer_Beep(&g_buzzer, 1000, 500);
            g_home_goals = 0;
            Display_UpdateScores();
        } else {
            Buzzer_Beep(&g_buzzer, 500, 200);
        }
    }

    HAL_Delay(10);
}
