#ifndef LINE_TRACING_MOCK_HAL_H
#define LINE_TRACING_MOCK_HAL_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct { uint32_t IDR, ODR; } MockGPIO;
typedef struct { int compare[4]; uint16_t counter; } TIM_HandleTypeDef;
typedef int UART_HandleTypeDef;
typedef int I2C_HandleTypeDef;
static MockGPIO gpio_e, gpio_f, gpio_g;
#define GPIOE (&gpio_e)
#define GPIOF (&gpio_f)
#define GPIOG (&gpio_g)
#define GPIO_PIN_RESET 0
#define GPIO_PIN_0  (1U << 0)
#define GPIO_PIN_4  (1U << 4)
#define GPIO_PIN_5  (1U << 5)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_15 (1U << 15)
enum { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };
enum { TIM6_IRQn, HAL_OK = 0, HAL_TIMEOUT };
static TIM_HandleTypeDef htim1, htim2, htim3, htim4, htim5, htim6, htim8;
static UART_HandleTypeDef huart1;
static I2C_HandleTypeDef hi2c1;

static uint32_t mock_tick = 1000;
static int mock_running, finish_calls;
static int requested_left, requested_right, drive_calls;

static uint32_t HAL_GetTick(void) { return mock_tick; }
static int HAL_GPIO_ReadPin(MockGPIO *port, uint32_t pin) { return (port->IDR & pin) != 0; }
static void mock_set_compare(TIM_HandleTypeDef *timer, uint32_t channel, int pwm) {
    timer->compare[channel] = pwm;
}
#define __HAL_TIM_SET_COMPARE(t, ch, pwm) mock_set_compare((t), (ch), (pwm))
#define __HAL_TIM_GET_COUNTER(t) ((t)->counter)

static int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel) {
    (void)timer; (void)channel;
    return HAL_OK;
}
static void HAL_NVIC_SetPriority(int irq, unsigned first, unsigned second) {
    (void)irq; (void)first; (void)second;
}
static void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }
static int HAL_UART_Receive(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size, uint32_t wait) {
    (void)uart; (void)data; (void)size; (void)wait;
    return HAL_TIMEOUT;
}
static int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size, uint32_t wait) {
    (void)uart; (void)data; (void)size; (void)wait;
    return HAL_OK;
}

static int RaceTimer_Init(TIM_HandleTypeDef *timer, I2C_HandleTypeDef *i2c) {
    (void)timer; (void)i2c;
    mock_running = 0;
    return HAL_OK;
}
static int RaceTimer_IsRunning(void) { return mock_running; }
static void RaceTimer_Finish(void) {
    if ((gpio_f.IDR & (GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15)) ||
        (gpio_g.IDR & GPIO_PIN_0)) {
        fputs("RaceTimer_Finish was called with a white IR sensor\n", stderr);
        exit(EXIT_FAILURE);
    }
    ++finish_calls;
    mock_running = 0;
}
static void Error_Handler(void) {
    fputs("Firmware called Error_Handler\n", stderr);
    exit(EXIT_FAILURE);
}

static void observe_drive_request(int left, int right) {
    requested_left = left;
    requested_right = right;
    ++drive_calls;
}
static void mock_sensors(unsigned raw) {
    /* Active low on the board: X2 PF14, X1 PF13, X3 PF15, X4 PG0. */
    gpio_f.IDR = ((raw & 8U) ? 0U : GPIO_PIN_14) |
                 ((raw & 4U) ? 0U : GPIO_PIN_13) |
                 ((raw & 2U) ? 0U : GPIO_PIN_15);
    gpio_g.IDR = GPIO_PIN_4 | GPIO_PIN_5 | ((raw & 1U) ? 0U : GPIO_PIN_0);
}

#endif
