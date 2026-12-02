#ifndef RACE_TIMER_H
#define RACE_TIMER_H

/* Library revision 2026-12-01: start/finish validation, optional OLED. */

#include <stdbool.h>
#include "stm32f1xx_hal.h"

#ifndef HAL_I2C_MODULE_ENABLED
#error "Enable I2C1 with HAL in CubeMX before using race_timer.h"
#endif
#if USE_HAL_TIM_REGISTER_CALLBACKS != 0
#error "This library requires USE_HAL_TIM_REGISTER_CALLBACKS == 0"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* STM32F103ZE / STM32 HAL F1 / Cortex-M3 / soft-float.
 * Call once from main() after CubeMX peripheral initialization.
 * Requires the generated htim2..htim5 wheel encoders in encoder mode.
 * Starts any configured but stopped wheel encoders. Leaves counters intact.
 * TIM6: 1 ms update, NVIC enabled, HAL TIM register callbacks disabled.
 * At 8 MHz timer clock: PSC=7, ARR=999. HSI calibration default=16.
 * Optional OLED: SSD1306 128x32, I2C1 PB6/PB7, address 0x3C or 0x3D.
 * Connect the OLED before boot to display records. A missing display, failed
 * display initialization, or NULL display handle leaves timing and buzzer active.
 * Initializes only PG3 (KEY1, pull-up) and PG12 (active-high buzzer).
 * PF13/14/15 and PG0 must be digital inputs for the active-low IR end marker.
 * The library reads them at Finish and never drives motor PWM.
 * The caller owns ALL motor startup, control, feedback variables and stopping.
 * Requires a running DWT CYCCNT; do not stop/reset it in application code.
 * Returns HAL_ERROR for invalid TIM6 setup or an unavailable cycle counter.
 * INVALID / ENCODER SETUP indicates wheel encoders not ready.
 */
HAL_StatusTypeDef RaceTimer_Init(TIM_HandleTypeDef *timer, I2C_HandleTypeDef *display);

/* Call in the generated TIM6_IRQHandler(), instead of HAL_TIM_IRQHandler().
 * KEY1 is sampled every 1 ms. On a new press, any wheel encoder count change
 * in the preceding 50 ms invalidates the attempt before timing starts.
 * While running, forwards the student's HAL_TIM_PeriodElapsedCallback()
 * every 100 ms. That single callback must take less than 1 ms.
 * Does not define a second HAL_TIM_PeriodElapsedCallback().
 */
void RaceTimer_TIM6_IRQHandler(TIM_HandleTypeDef *timer);

/* Call at the top of EACH main-loop iteration (outside interrupts).
 * Returns a LATCHED run state: true from KEY1 detection until RaceTimer_Finish().
 * Releasing KEY1 does not end the run. This is not a raw button-level query.
 * False means waiting, finished, or invalid. The caller must stop its motors.
 * Also sends a pending result to the OLED while not running (may block).
 * A new press after the 1 s buzzer finishes starts the next run.
 * Keep calling this function while idle, so OLED results/retries are serviced.
 */
bool RaceTimer_IsRunning(void);

/* Call from main() when the caller's finish condition is met.
 * Requires all four IR sensors LOW at this call. If a sensor is HIGH, latches
 * INVALID / IR NOT ALL BLACK. A valid finish starts the 1 s buzzer.
 * Caller's motor-stop implementation runs separately from this function.
 * If an OLED was initialized, the next RaceTimer_IsRunning() displays the result.
 * Calls while not running have no effect on an existing valid record.
 * Student code must call its own motor_stop() immediately after this function.
 */
void RaceTimer_Finish(void);

/* Clock/TIM6/KEY1/buzzer/IRQ/vector/DWT changes can invalidate a run.
 * IRQ gaps >3 ms, accumulated timing mismatch >2 ms, callbacks >=1 ms
 * also invalidate it. On INVALID, this library STILL does not stop motors.
 * Reset after correcting the cause. Display is in ms; clock accuracy applies.
 * The measured finish remains the caller's RaceTimer_Finish() timestamp.
 * The input check sees sensor levels; it cannot identify the physical finish line.
 * These checks do not isolate this code from arbitrary firmware on the MCU.
 */

#ifdef __cplusplus
}
#endif
#endif
