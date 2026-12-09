/* USER CODE BEGIN Header */

/**

  **

  * @file           : main.c

  * @brief          : Main program body

  **

  * @attention

  *

  * Copyright (c) 2026 STMicroelectronics.

  * All rights reserved.

  *

  * This software is licensed under terms that can be found in the LICENSE file

  * in the root directory of this software component.

  * If no LICENSE file comes with this software, it is provided AS-IS.

  *

  **

  */

/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "main.h"

/* Private includes ----------------------------------------------------------*/

/* USER CODE BEGIN Includes */

#include <stdio.h>

#include "race_timer.h" /* TA-supplied library, NOT a local race_timer.c */
#include <stdlib.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */

char msg[] = "KEY1 Pressed!\r\n";

#define LED_RED 0b00000100

#define LED_GREEN (LED_RED << 1)

#define LED_BLUE (LED_RED << 2)

#define LED_WHITE (LED_RED | LED_GREEN | LED_BLUE)

#define LED_YELLOW (LED_RED | LED_GREEN)

#define LED_PURPLE (LED_RED | LED_BLUE)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim1;

TIM_HandleTypeDef htim2;

TIM_HandleTypeDef htim3;

TIM_HandleTypeDef htim4;

TIM_HandleTypeDef htim5;

TIM_HandleTypeDef htim6;

TIM_HandleTypeDef htim7;

TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart1;
I2C_HandleTypeDef hi2c1; /* OLED via I2C1 on PB6/PB7. */

/* USER CODE BEGIN PV */
/* Tune on the actual robot before track evaluation. */
#define BLACK_LEVEL GPIO_PIN_RESET /* change to SET if black reads 1 */
#define REVERSE_SENSOR_ORDER 0
#define CONTROL_MS 2U
#define PWM_MAX 399
#define PWM_MIN 200 /* minimum moving PWM, verify on floor */
#define STRAIGHT_PWM 300
#define FAST_PWM 330
#define FAST_AFTER_MS 160U
/* Q4 map hints from the actual CCW main-track PHOTO + Q3A VIDEO.
   Times below are milliseconds after KEY1, not video timestamps.
   They are only SOFT SPEED HINTS; every steering action stays IR-guided.
   If battery/starting point changes, times will drift, but no turn is forced.
 */
#define MAP_HINTS_ENABLED 0
#define MAP_STRAIGHT_PWM 370
#define MAP_CENTER_STABLE_MS 120U
#define MAP_FIRST_STRAIGHT_BEGIN 0U
#define MAP_FIRST_STRAIGHT_END 1400U
#define MAP_BOTTOM_STRAIGHT_BEGIN 2450U
#define MAP_BOTTOM_STRAIGHT_END 3000U
#define MAP_FINISH_APPROACH_BEGIN 15400U
#define MAP_FINISH_APPROACH_END 16800U
/* Restore the sensor-guided corner profile from 04-hairpin (fa19cc5).
   This is a reverse REQUEST delay, not a turn duration. safe_side() still
   enforces the full 10ms zero-output interval before a polarity change. */
#define PIVOT_AFTER_MS 4U
static uint32_t straight_since, edge_since;
static int straight_active, edge_side, cruise_pwm = STRAIGHT_PWM;
#define SEARCH_PWM 300
#define CENTER_CONFIRM_MS 10U
/* Higher outer-wheel PWM with shorter experimental holds. Both timers start
   once per confirmed strong bend; neither measures the physical angle. */
#define RIGHT_TURN_HOLD_MS 280U
#define LEFT_TURN_HOLD_MS 140U
#define RIGHT_CURVE_PWM 390
#define LEFT_CURVE_PWM 375
#define HOLD_INNER_PWM 200
#define RIGHT_CENTER_CONFIRM_MS 40U
#define LEFT_CENTER_CONFIRM_MS 16U
static int hold_side;
static uint32_t hold_since;
/* TA's RaceTimer owns KEY1 timing, 1-second buzzer and OLED display.
   The finish detector is armed only AFTER departing the start stripe. */
#define FINISH_ARM_AFTER_MS 150U
/* Additional feature: select a lateral X coordinate while idle using KEY2/KEY3.
 */
#define ENABLE_COORDINATE_INPUT 1
#define COORDINATE_ERROR_STEP 10
#define COORDINATE_KEY_DEBOUNCE_MS 60U
static uint8_t timer_was_running = 0U;
static uint8_t finish_latched = 0U;
static uint8_t finish_armed = 0U;
static uint32_t run_started_at = 0U;
static int8_t requested_x = 0; /* -1 = left of line, 0 = center, +1 = right */
static uint8_t coordinate_keys_released = 1U;
static uint32_t coordinate_key_since = 0U;
static uint8_t history[4];
static int last_side = 0, last_error = 0;
static uint32_t lost_since;
static uint8_t losing, seen_line;
static int out_left, out_right;
static int turn_side;
static uint32_t center_since;
static uint8_t centering;
#define SHARP_REVERSE_PWM 399
#define PAIR_REVERSE_PWM 150
#define RECOVERY_REVERSE_PWM 250
#define ENABLE_REVERSE 1 /* verify motor driver supports reverse */
#define SWAP_MOTOR_SIDES 0
/* Optional: boost ONLY the OUTER REAR wheel during strong corners.
   Keep disabled until wheel channel wiring is physically verified.
   Pair 12 = the first forward/reverse PWM pair, pair 34 = the second.
   These are ASSUMPTIONS, not established hardware facts. */
#define REAR_CORNER_ASSIST 0
#define REAR_BOOST_PWM 12
#define LEFT_REAR_PAIR_IS_34 1
#define RIGHT_REAR_PAIR_IS_34 1
#if (LEFT_REAR_PAIR_IS_34 != 0 && LEFT_REAR_PAIR_IS_34 != 1) ||                \
    (RIGHT_REAR_PAIR_IS_34 != 0 && RIGHT_REAR_PAIR_IS_34 != 1)
#error Rear wheel pair selector must be 0 or 1
#endif
static int applied_left, applied_right;
static int left_last_direction, right_last_direction;
static uint32_t left_off_since, right_off_since;
#define MOTOR_REVERSE_DEADTIME_MS 10U
/* 바깥 센서 입력을 6ms 확인한 뒤 회전을 확정한다.
   3샘플 다수결 필터는 유지하고 초기 반응만 2ms 앞당긴다. */
#define EDGE_CONFIRM_MS 6U
/* 커브를 늦게 인지하는 문제 해결: 필터 확정 전에 원시 센서로 선제 조향. */
#define EARLY_CURVE_ENABLED 0 /* Disable raw-sensor pre-steering for direction diagnosis. */
#define EARLY_CURVE_CONFIRM_SAMPLES 2U /* CONTROL_MS=2ms: 연속 2번 */
#define EARLY_CURVE_ARM_MS 150U        /* 출발 마커 근처 오인식 방지 */
#define EARLY_CURVE_INNER_PWM                                                  \
  0 /* 안쪽 모터 출력 차단: 역회전 deadtime 선행                             \
     */
#define EARLY_CURVE_OUTER_PWM 365 /* 바깥쪽 모터로 빠른 방향 변경 */
#define OPPOSITE_CONFIRM_MS 40U
#define AMBIGUOUS_LIMIT_MS 80U
static uint8_t candidate_edge;
static uint32_t candidate_since;
/* Live Expressions에서 선제 조향 발생 여부를 확인할 수 있는 관찰 변수. */
volatile uint32_t q6_early_turn_count = 0U;
volatile uint32_t q6_early_turn_last_ms = 0U;
volatile uint8_t q6_early_turn_last_raw = 0U;
static int8_t early_curve_side = 0;
static uint8_t early_curve_samples = 0U;
static uint8_t early_curve_reported = 0U;
static int tracked_error;
static int smooth_error;
/* Straight-only PD: fixed point error (x16), 2 ms sample interval. */
#define CENTER_KP 2
#define CENTER_KD 1
#define CENTER_LIMIT 40
static int center_filtered, center_previous, center_output;
static uint8_t center_pd_valid;
static uint8_t track_valid;
/* Choose a contiguous black cluster, not the average of separate lines. */
static uint8_t select_line(uint8_t mask) {
  if (!mask || mask == 15)
    return mask;
  /* On 1110/0111 the outer sensor has already found a bend: retain
     the three-sensor footprint for a mild early correction. 1111 is
     handled as a finish marker in main() BEFORE entering this function. */
  if (mask == 14U || mask == 7U)
    return mask;
  /* Prefer the contiguous pair even before the first turn is latched.
     Otherwise 1101 averages to a weak left error and the isolated right
     sensor can win the next sample on the straight-to-left transition. */
  if (turn_side <= 0 && mask == 0x0DU)
    return 0x0CU; /* 1101 -> 1100 */
  if (turn_side >= 0 && mask == 0x0BU)
    return 0x03U; /* 1011 -> 0011 */
  /* Retain the central pair in other wide/noisy footprints. */
  if ((mask & 6) == 6) {

    return 6;
  }
  if (mask == 10 || mask == 5 || mask == 9) {
    uint8_t best = 0;
    int cost_best = 1000;
    for (int i = 0; i < 4; i++)
      if (mask & (8U >> i)) {
        int e = 10 * (2 * i - 3);
        int cost = abs(e - (track_valid ? tracked_error : 0));
        if (turn_side && e * turn_side < 0)
          cost += 65;
        if (!turn_side && (i == 1 || i == 2))
          cost -= 28;
        if (cost < cost_best) {
          cost_best = cost;
          best = 8U >> i;
        }
      }
    return best;
  }
  return mask;
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

void SystemClock_Config(void);

static void MX_GPIO_Init(void);

static void MX_USART1_UART_Init(void);

static void MX_TIM7_Init(void);

static void MX_TIM1_Init(void);

static void MX_TIM8_Init(void);

static void MX_TIM2_Init(void);

static void MX_TIM3_Init(void);

static void MX_TIM4_Init(void);

static void MX_TIM5_Init(void);

static void MX_TIM6_Init(void);
static void MX_I2C1_Init(void);

/* USER CODE BEGIN PFP */

void turn_on_led(int color);

void turn_off_led(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */
void turn_on_led(int color) { GPIOE->ODR = (GPIOE->ODR & ~0x1CU) | color; }
void turn_off_led(void) { turn_on_led(0); }
static int limit(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
/* Forward polarity preserved from the supplied motor_forward().
   Only one direction input of each motor is energized. */
static void motor_pair(TIM_HandleTypeDef *t, uint32_t f, uint32_t r, int v) {
  v = limit(v, -PWM_MAX, PWM_MAX);
  if (v >= 0) {
    __HAL_TIM_SET_COMPARE(t, r, 0);
    __HAL_TIM_SET_COMPARE(t, f, v);
  } else {
    __HAL_TIM_SET_COMPARE(t, f, 0);
    __HAL_TIM_SET_COMPARE(t, r, -v);
  }
}
/* 마지막 구동 방향을 기억해 전진 -> 출력 0 -> 역회전에서도
   총 10ms의 출력 차단 시간이 확보되도록 한다. */
static int safe_side(int target, int *applied, int *last_direction,
                     uint32_t *off_since) {
  uint32_t now = HAL_GetTick();
  int direction = (target > 0) - (target < 0);
  int applied_direction = (*applied > 0) - (*applied < 0);
  if (*applied && direction != applied_direction) {
    *applied = 0;
    *off_since = now;
  }
  if (!direction)
    return 0;
  if (*last_direction && direction != *last_direction &&
      (uint32_t)(now - *off_since) < MOTOR_REVERSE_DEADTIME_MS)
    return 0;
  *applied = target;
  *last_direction = direction;
  return target;
}
/* One logical PWM per side remains the default (Q4A behavior).
   corner_side < 0: left curve -> outer side RIGHT.
   corner_side > 0: right curve -> outer side LEFT.
   Optional rear assist is intentionally small and does NOT replace
   the left/right differential or the reversing inner motors. */
static void drive_internal(int left, int right, int corner_side) {
  out_left = left;
  out_right = right;
  if (SWAP_MOTOR_SIDES) {
    int temp = left;
    left = right;
    right = temp;
    corner_side = -corner_side;
  }
  left = safe_side(left, &applied_left, &left_last_direction, &left_off_since);
  right =
      safe_side(right, &applied_right, &right_last_direction, &right_off_since);
  int left_rear = left, right_rear = right;
#if REAR_CORNER_ASSIST
  if (corner_side > 0 && left > 0)
    left_rear = limit(left + REAR_BOOST_PWM, 0, PWM_MAX);
  if (corner_side < 0 && right > 0)
    right_rear = limit(right + REAR_BOOST_PWM, 0, PWM_MAX);
#else
  (void)corner_side;
#endif
#if LEFT_REAR_PAIR_IS_34
  motor_pair(&htim8, TIM_CHANNEL_2, TIM_CHANNEL_1, left);
  motor_pair(&htim8, TIM_CHANNEL_4, TIM_CHANNEL_3, left_rear);
#else
  motor_pair(&htim8, TIM_CHANNEL_2, TIM_CHANNEL_1, left_rear);
  motor_pair(&htim8, TIM_CHANNEL_4, TIM_CHANNEL_3, left);
#endif
#if RIGHT_REAR_PAIR_IS_34
  motor_pair(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, right);
  motor_pair(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4, right_rear);
#else
  motor_pair(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, right_rear);
  motor_pair(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4, right);
#endif
}
static void drive(int left, int right) { drive_internal(left, right, 0); }
static void motor_stop(void) { drive(0, 0); }
/* Physical left-to-right sensor order: X2, X1, X3, X4.
   X1=PF13, X2=PF14, X3=PF15, X4=PG0 (verified by user).
   Output mask has 1 for BLACK, e.g. two centered black = 0b0110. */
static uint8_t raw_sensors(void) {
  uint8_t b[4] = {
      HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_14) == BLACK_LEVEL, /* left X2 */
      HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_13) == BLACK_LEVEL, /* inner left X1 */
      HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_15) == BLACK_LEVEL, /* inner right X3 */
      HAL_GPIO_ReadPin(GPIOG, GPIO_PIN_0) == BLACK_LEVEL   /* right X4 */
  };
  uint8_t mask = 0;
  for (int i = 0; i < 4; i++)
    mask |= b[REVERSE_SENSOR_ORDER ? 3 - i : i] << (3 - i);
  return mask;
}
static uint8_t filtered_sensors(uint8_t raw) {
  uint8_t mask = 0;
  for (int i = 0; i < 4; i++) {
    history[i] = ((history[i] << 1) | ((raw >> (3 - i)) & 1U)) & 7U;
    uint8_t h = history[i];
    if (((h & 1U) + ((h >> 1) & 1U) + ((h >> 2) & 1U)) >= 2U)
      mask |= 1U << (3 - i);
  }
  return mask;
}
/* Signed differential steering; negative PWM requests reverse. */
static void steer(int side, int inner, int outer) {
  if (side < 0)
    drive(inner, outer);
  else
    drive(outer, inner);
}
static void steer_strong_corner(int side, int inner, int outer) {
  if (side < 0)
    drive_internal(inner, outer, side);
  else
    drive_internal(outer, inner, side);
}
static void reset_center_pd(void) {
  center_filtered = 0;
  center_previous = 0;
  center_output = 0;
  center_pd_valid = 0;
}
static void center_drive(int error, int base) {
  /* Setpoint is the BLACK-line position relative to the robot center.
     X=-1 (left of line) => line should be on the right (+10).
     This affects motor PWM; default X=0 preserves the original PD. */
  int desired_line_error = -COORDINATE_ERROR_STEP * (int)requested_x;
  int feedback_error = error - desired_line_error;
  if (!center_pd_valid) {
    center_filtered = feedback_error * 16;
    center_previous = center_filtered;
    center_pd_valid = 1;
  } else {
    center_filtered = (3 * center_filtered + feedback_error * 16) / 4;
  }
  int u = (CENTER_KP * center_filtered +
           CENTER_KD * (center_filtered - center_previous)) /
          16;
  center_previous = center_filtered;
  u = limit(u, -CENTER_LIMIT, CENTER_LIMIT);
  /* Limit abrupt changes in steering, not forward speed. */
  center_output += limit(u - center_output, -6, 6);
  drive(base + center_output, base - center_output);
}
/* Sensor-gated map speed hint. The plan NEVER changes turn_side,
   motor direction, line selection or finish detection. A wrong time
   estimate therefore cannot command an off-line turn. */
static uint8_t map_is_known_straight(uint32_t elapsed) {
#if MAP_HINTS_ENABLED
  return (elapsed >= MAP_FIRST_STRAIGHT_BEGIN &&
          elapsed < MAP_FIRST_STRAIGHT_END) ||
         (elapsed >= MAP_BOTTOM_STRAIGHT_BEGIN &&
          elapsed < MAP_BOTTOM_STRAIGHT_END) ||
         (elapsed >= MAP_FINISH_APPROACH_BEGIN &&
          elapsed < MAP_FINISH_APPROACH_END);
#else
  (void)elapsed;
  return 0U;
#endif
}
static int map_straight_target(uint32_t now, uint32_t stable, int base_target) {
#if MAP_HINTS_ENABLED
  /* The only additional command is faster STRAIGHT speed after stable
     center detection. Never apply for an offset coordinate setpoint. */
  if (requested_x == 0 && stable >= MAP_CENTER_STABLE_MS &&
      map_is_known_straight(now - run_started_at) &&
      base_target < MAP_STRAIGHT_PWM)
    return MAP_STRAIGHT_PWM;
#endif
  return base_target;
}
/* 비트 순서는 왼쪽부터 8, 4, 2, 1이며 부호는 선이 치우친 방향이다.
   디지털 센서의 편차 크기를 사용하며 실제 커브 반경을 측정하지는 않는다. */
static int line_error(uint8_t mask) {
  static const int w[4] = {-3, -1, 1, 3};
  int sum = 0, n = 0;
  for (int i = 0; i < 4; i++)
    if (mask & (8U >> i)) {
      sum += w[i];
      n++;
    }
  return n ? 10 * sum / n : 0;
}
/* An opposite turn needs an unambiguous outer pair in the live sample.
   Wide footprints (1110/0111) can include a nearby lane at a hairpin. */
static int strong_raw_side(uint8_t raw) {
  if (raw == 0x08U || raw == 0x0CU)
    return -1;
  if (raw == 0x01U || raw == 0x03U)
    return 1;
  return 0;
}
static int initial_raw_side(uint8_t raw) {
  if (raw == 0x0DU)
    return -1; /* left pair plus isolated right */
  if (raw == 0x0BU)
    return 1; /* right pair plus isolated left */
  return strong_raw_side(raw);
}
/* 원시 센서의 커브 예고 패턴: 1110/0111, 1100/0011, 1000/0001.
   1111(출발/종료 마커)과 모호한 분리 패턴은 의도적으로 제외한다.
   주의: 방향을 '확정'하는 함수가 아니라 선제 조향 신호일 뿐이다. */
static int early_curve_raw_side(uint8_t raw) {
  if (raw == 0x0EU || raw == 0x0CU || raw == 0x08U)
    return -1;
  if (raw == 0x07U || raw == 0x03U || raw == 0x01U)
    return 1;
  return 0;
}

/* 비역회전 선제 조향. 강한 피벗에 진입하기 전에 안쪽 모터를 끊어
   safe_side()의 역회전 deadtime을 미리 소모하고 바깥쪽으로 회전을 시작한다. */
static void early_curve_steer(int side) {
  steer(side, EARLY_CURVE_INNER_PWM, EARLY_CURVE_OUTER_PWM);
  turn_on_led(LED_YELLOW);
}

static uint8_t turn_hold_running(uint32_t now) {
  if (!hold_side || turn_side != hold_side)
    return 0U;
  uint32_t duration = hold_side > 0 ? RIGHT_TURN_HOLD_MS : LEFT_TURN_HOLD_MS;
  return (uint32_t)(now - hold_since) < duration;
}
static int turn_outer_pwm(int side) {
  return side > 0 ? RIGHT_CURVE_PWM : LEFT_CURVE_PWM;
}
/* After the filtered sensor cluster stabilizes, reduce inner-wheel reverse.
   The existing direction-change deadtime still applies to every request. */
static int corner_inner_pwm(uint8_t mask) {
  if (!ENABLE_REVERSE)
    return 0;
  return (mask == 0x0CU || mask == 0x03U) ? -PAIR_REVERSE_PWM
                                          : -SHARP_REVERSE_PWM;
}
static void follow(uint8_t mask, uint32_t now, uint8_t clean_center) {
  if (!mask) {
    reset_center_pd();
    straight_active = 0;
    cruise_pwm = STRAIGHT_PWM;
    edge_side = 0;
    centering = 0;
    if (!losing) {
      losing = 1;
      lost_since = now;
    }
    uint32_t elapsed = now - lost_since;
    int side = turn_side ? turn_side : (last_side ? last_side : 1);
    /* Keep the original recovery direction; do not sweep onto adjacent lanes.
     */
    turn_on_led(LED_RED);
    if (!turn_side && abs(tracked_error) <= 10 && elapsed < 24U)
      drive(230, 230);
    else
      steer(side, ENABLE_REVERSE ? -RECOVERY_REVERSE_PWM : 0, SEARCH_PWM);
    return;
  }
  losing = 0;
  seen_line = 1;
  int error = line_error(mask);
  tracked_error = error;
  track_valid = 1;
  smooth_error = (3 * smooth_error + error) / 4;
  int mag = abs(error);
  int side = error < 0 ? -1 : 1;
  /* 방향 확인을 통과한 센서 정보만 라인 유실 시 복구 방향에 저장한다. */
  if (error)
    last_side = side;
  if (mag >= 20 || turn_side) {
    reset_center_pd();
    straight_active = 0;
    cruise_pwm = STRAIGHT_PWM;
  }
  if (mag >= 20) {
    turn_side = side;
    if (hold_side != side) {
      hold_side = side;
      hold_since = now;
    }
    if (edge_side != side) {
      edge_side = side;
      edge_since = now;
    }
    centering = 0;
    turn_on_led(LED_YELLOW);
    /* Strong patterns keep the reverse-assisted correction. A fresh
       opposite bend replaces the current hold after confirmation. */
    if ((uint32_t)(now - edge_since) >= PIVOT_AFTER_MS)
      steer_strong_corner(side, corner_inner_pwm(mask), turn_outer_pwm(side));
    else
      steer_strong_corner(side, 0, turn_outer_pwm(side));
  } else if (mag > 0) {
    edge_side = 0;
    centering = 0;
    turn_on_led(LED_YELLOW);
    if (turn_side) {
      if (side == turn_side && turn_hold_running(now)) {
        steer(side, HOLD_INNER_PWM, turn_outer_pwm(side));
      } else {
        int correction = limit(abs(smooth_error) * 3, 12, 42);
        steer(side, 270 - correction, 270 + correction);
      }
    } else {
      straight_active = 0;
      cruise_pwm = STRAIGHT_PWM;
      center_drive(error, cruise_pwm);
    }
  } else if (turn_side) {
    edge_side = 0;
    uint8_t holding = turn_hold_running(now);
    uint32_t confirm = hold_side > 0   ? RIGHT_CENTER_CONFIRM_MS
                       : hold_side < 0 ? LEFT_CENTER_CONFIRM_MS
                                       : CENTER_CONFIRM_MS;
    /* Count fresh raw+filtered center evidence only AFTER the hold. */
    if (holding || !clean_center)
      centering = 0;
    else if (!centering) {
      centering = 1;
      center_since = now;
    }
    if (centering && (uint32_t)(now - center_since) >= confirm) {
      turn_side = 0;
      centering = 0;
      hold_side = 0;
      drive(STRAIGHT_PWM, STRAIGHT_PWM);
      turn_on_led(LED_GREEN);
    } else if (holding) {
      steer(turn_side, HOLD_INNER_PWM, turn_outer_pwm(turn_side));
      turn_on_led(LED_YELLOW);
    } else {
      /* 04-hairpin's gentle forward correction during confirmation. */
      steer(turn_side, 245, 285);
      turn_on_led(LED_YELLOW);
    }
  } else {
    edge_side = 0;
    if (!straight_active) {
      straight_active = 1;
      straight_since = now;
    }
    uint32_t stable = now - straight_since;
    /* Q3: Straight-only earlier acceleration; turn and recovery unchanged.
       Do not accelerate on unconfirmed center/curve patterns. */
    int target = stable >= 210U   ? FAST_PWM
                 : stable >= 140U ? 300
                 : stable >= 70U  ? 290
                                  : STRAIGHT_PWM;
    target = map_straight_target(now, stable, target);
    cruise_pwm = limit(cruise_pwm + 2, STRAIGHT_PWM, target);
    center_drive(0, cruise_pwm);
    turn_on_led(LED_GREEN);
  }
  last_error = error;
}
/* 직선과 커브 모두 동일한 2ms 주기로 새 센서를 읽어 출력을 결정한다. */
static void track_step(uint8_t raw, uint32_t now) {
  uint8_t filtered = filtered_sensors(raw);
  uint8_t mask = filtered;
  /* 출발선의 전체 검정 처리는 기존 종료 판정과 분리하여 유지한다. */
  if (raw == 0x0FU || mask == 0x0FU)
    mask = 0x06U;
  mask = select_line(mask);

  /* 필터로 3샘플 확인하기 전에, 원시 센서 2회 연속 동일 방향이면
     선제 조향만 시작한다. turn_side/hold_side는 아직 확정하지 않는다. */
  int raw_approach = early_curve_raw_side(raw);
  if (EARLY_CURVE_ENABLED && !turn_side && seen_line &&
      (uint32_t)(now - run_started_at) >= EARLY_CURVE_ARM_MS && raw_approach) {
    if (early_curve_side == raw_approach) {
      if (early_curve_samples < EARLY_CURVE_CONFIRM_SAMPLES)
        ++early_curve_samples;
    } else {
      early_curve_side = (int8_t)raw_approach;
      early_curve_samples = 1U;
      early_curve_reported = 0U;
    }
  } else {
    early_curve_side = 0;
    early_curve_samples = 0U;
    early_curve_reported = 0U;
  }
  uint8_t early_ready = (early_curve_samples >= EARLY_CURVE_CONFIRM_SAMPLES);
  if (early_ready && !early_curve_reported) {
    q6_early_turn_count++;
    q6_early_turn_last_ms = now - run_started_at;
    q6_early_turn_last_raw = raw;
    early_curve_reported = 1U;
  }

  int error = line_error(mask);
  int side = (error > 0) - (error < 0);
  /* A weak opposite footprint must not reverse an already confirmed bend.
     Keep the turn active until both filtered and live sensors see the
     opposite outer pair for the normal confirmation interval. */
  if (turn_side && side && side != turn_side &&
      (abs(error) < 20 || strong_raw_side(raw) != side)) {
    mask = 0x06U;
    error = 0;
    side = 0;
  }
  if (side &&
      ((turn_side && side != turn_side) || (!turn_side && abs(error) >= 20))) {
    reset_center_pd();
    straight_active = 0;
    cruise_pwm = STRAIGHT_PWM;
    edge_side = 0;
    centering = 0;
    losing = 0;
    seen_line = 1;
    uint32_t wait = turn_side ? OPPOSITE_CONFIRM_MS : EDGE_CONFIRM_MS;
    uint8_t direction_key = side < 0 ? 8 : 1;
    if (candidate_edge != direction_key) {
      candidate_edge = direction_key;
      candidate_since = now;
    }
    if ((uint32_t)(now - candidate_since) < wait) {
      /* 04-hairpin: preserve the confirmed bend while rejecting a
         brief outside-lane hit. Change direction after confirmation. */
      if (turn_side)
        steer(turn_side, 200, 280);
      else if (early_ready && early_curve_side == side)
        early_curve_steer(side);
      else if (track_valid && abs(tracked_error) <= 10)
        drive(230, 230);
      else
        steer(side, 200, 280);
      return;
    }
    /* A filtered edge alone can be the previous footprint. Require the
       live outer sensor or contiguous pair to agree before the first
       strong turn is committed. Keep moving forward if it disagrees. */
    if (!turn_side && initial_raw_side(raw) != side) {
      candidate_edge = 0U;
      drive(230, 230);
      return;
    }
    turn_side = side;
    /* Start the new direction from confirmation, never from a transient. */
    if (hold_side != side) {
      hold_side = side;
      hold_since = now;
    }
    candidate_edge = 0U;
  } else
    candidate_edge = 0U;

  /* 1110/0111은 편차가 ±10이라 기존에는 약한 PD만 수행했다.
     원시 센서가 2회 연속 일치하면 '회전 확정' 전에도 먼저 조향한다. */
  if (!turn_side && early_ready && abs(error) < 20) {
    straight_active = 0;
    cruise_pwm = STRAIGHT_PWM;
    reset_center_pd();
    /* Early raw sensing has already confirmed the corner direction twice.
       Latch it as the active turn so a stale filtered footprint from the
       preceding straight cannot immediately start the opposite turn. */
    turn_side = early_curve_side;
    hold_side = early_curve_side;
    hold_since = now;
    edge_side = early_curve_side;
    edge_since = now;
    centering = 0U;
    early_curve_steer(early_curve_side);
    return;
  }

  if (raw != 6 && mask != 6) {
    straight_active = 0;
    cruise_pwm = STRAIGHT_PWM;
  }
  if (raw != 6 && mask == 6) {
    cruise_pwm = STRAIGHT_PWM;
    straight_active = 0;
    reset_center_pd();
  }
  uint8_t clean_center = (raw == 6U && filtered == 6U);
  follow(mask, now, clean_center);
  if (raw != 6 && mask == 6)
    straight_active = 0;
}
/* Reset tracking history; motor direction/deadtime history survives a restart.
 */
static void reset_tracking_for_start(uint32_t now) {
  straight_since = now;
  edge_since = now;
  straight_active = 0;
  edge_side = 0;
  cruise_pwm = STRAIGHT_PWM;
  last_side = 0;
  last_error = 0;
  lost_since = now;
  losing = 0;
  seen_line = 0;
  out_left = 0;
  out_right = 0;
  turn_side = 0;
  center_since = now;
  centering = 0;
  hold_side = 0;
  hold_since = now;
  /* Idle motor_stop() owns the actual output state and cutoff timestamps. */
  candidate_edge = 0;
  candidate_since = now;
  early_curve_side = 0;
  early_curve_samples = 0U;
  early_curve_reported = 0U;
  q6_early_turn_count = 0U;
  q6_early_turn_last_ms = 0U;
  q6_early_turn_last_raw = 0U;
  tracked_error = 0;
  smooth_error = 0;
  track_valid = 0;
  reset_center_pd();
  finish_armed = 0U;
  uint8_t initial = raw_sensors();
  for (int i = 0; i < 4; ++i)
    history[i] = (initial & (8U >> i)) ? 7U : 0U;
}
/* Idle-time optional input: KEY2 cycles X=-1,0,+1; KEY3 resets X=0.
   PE LEDs indicate the selected input. The motor PD uses this setpoint. */
static void update_coordinate_input(uint32_t now) {
#if ENABLE_COORDINATE_INPUT
  uint8_t k2 = (HAL_GPIO_ReadPin(GPIOG, GPIO_PIN_4) == GPIO_PIN_RESET);
  uint8_t k3 = (HAL_GPIO_ReadPin(GPIOG, GPIO_PIN_5) == GPIO_PIN_RESET);
  if (!k2 && !k3 && now - coordinate_key_since >= COORDINATE_KEY_DEBOUNCE_MS)
    coordinate_keys_released = 1U;
  if (coordinate_keys_released && (k2 || k3)) {
    coordinate_keys_released = 0U;
    coordinate_key_since = now;
    if (k3)
      requested_x = 0;
    else
      requested_x = (requested_x == 1) ? -1 : (requested_x + 1);
  }
#endif
  if (requested_x < 0)
    turn_on_led(LED_BLUE);
  else if (requested_x > 0)
    turn_on_led(LED_RED);
  else
    turn_on_led(LED_GREEN);
}
/* The RaceTimer library now performs finish timing, 1-s buzzer and OLED. */

/* USER CODE END 0 */

/**

  * @brief  The application entry point.

  * @retval int

  */

int main(void) {
  /* USER CODE BEGIN 1 */
  uint32_t last_control;
  /* USER CODE END 1 */

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM7_Init();
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM6_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
    Error_Handler();
  motor_stop();
  /* TIM6 IRQ priority 0/0 is explicitly required by the new TA notice. */
  HAL_NVIC_SetPriority(TIM6_IRQn, 0U, 0U);
  HAL_NVIC_EnableIRQ(TIM6_IRQn);
  /* RaceTimer_Init starts/manages the timing subsystem per TA API. */
  if (RaceTimer_Init(&htim6, &hi2c1) != HAL_OK)
    Error_Handler();
  last_control = HAL_GetTick();
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    uint8_t timer_running = RaceTimer_IsRunning() ? 1U : 0U;
    uint32_t now = HAL_GetTick();

    /* The library, not this file, handles KEY1 and the timing state. */
    if (!timer_running) {
      motor_stop();
      timer_was_running = 0U;
      finish_latched = 0U;
      update_coordinate_input(now);
      continue;
    }
    /* Guard against unexpected library behavior after Finish():
       never resume motion until IsRunning() first reports false. */
    if (finish_latched) {
      motor_stop();
      continue;
    }

    /* A rising edge of the library's running flag marks a new attempt. */
    if (!timer_was_running) {
      timer_was_running = 1U;
      run_started_at = now;
      reset_tracking_for_start(now);
      last_control = now - CONTROL_MS;
    }

    /* CHECK FINISH BEFORE filtering/steering. Do not smooth the TA's
       all-four-black requirement into a 2-sensor center reading. */
    uint8_t raw = raw_sensors();
    if (!finish_armed &&
        (uint32_t)(now - run_started_at) >= FINISH_ARM_AFTER_MS && raw != 0x0FU)
      finish_armed = 1U;

    if (finish_armed && raw == 0x0FU) {
      finish_latched = 1U;
      RaceTimer_Finish(); /* Capture finish before changing motor outputs. */
      motor_stop();       /* The library never stops the motors itself. */
      continue;
    }

    if ((uint32_t)(now - last_control) < CONTROL_MS)
      continue;
    last_control = now;
    track_step(raw, now);
  }
  /* USER CODE END 3 */
}

/**

  * @brief System Clock Configuration

  * @retval None

  */

void SystemClock_Config(void)

{

  RCC_OscInitTypeDef RCC_OscInitStruct = {0};

  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters

  * in the RCC_OscInitTypeDef structure.

  */

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;

  RCC_OscInitStruct.HSIState = RCC_HSI_ON;

  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)

  {

    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks

  */

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK

                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;

  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;

  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;

  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)

  {

    Error_Handler();
  }
}

/**

  * @brief TIM1 Initialization Function

  * @param None

  * @retval None

  */

static void MX_TIM1_Init(void)

{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  TIM_OC_InitTypeDef sConfigOC = {0};

  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */

  htim1.Instance = TIM1;

  htim1.Init.Prescaler = 0;

  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim1.Init.Period = 399;

  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

  htim1.Init.RepetitionCounter = 0;

  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)

  {

    Error_Handler();
  }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)

  {

    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)

  {

    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;

  sConfigOC.Pulse = 0;

  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;

  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;

  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;

  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)

  {

    Error_Handler();
  }

  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;

  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;

  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;

  sBreakDeadTimeConfig.DeadTime = 0;

  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;

  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;

  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;

  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

  HAL_TIM_MspPostInit(&htim1);
}

/**

  * @brief TIM2 Initialization Function

  * @param None

  * @retval None

  */

static void MX_TIM2_Init(void)

{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */

  htim2.Instance = TIM2;

  htim2.Init.Prescaler = 0;

  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim2.Init.Period = 65535;

  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;

  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC1Filter = 0;

  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC2Filter = 0;

  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)

  {

    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
}

/**

  * @brief TIM3 Initialization Function

  * @param None

  * @retval None

  */

static void MX_TIM3_Init(void)

{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */

  htim3.Instance = TIM3;

  htim3.Init.Prescaler = 0;

  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim3.Init.Period = 65535;

  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;

  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC1Filter = 0;

  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC2Filter = 0;

  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)

  {

    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
}

/**

  * @brief TIM4 Initialization Function

  * @param None

  * @retval None

  */

static void MX_TIM4_Init(void)

{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */

  htim4.Instance = TIM4;

  htim4.Init.Prescaler = 0;

  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim4.Init.Period = 65535;

  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;

  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC1Filter = 0;

  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC2Filter = 0;

  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)

  {

    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
}

/**

  * @brief TIM5 Initialization Function

  * @param None

  * @retval None

  */

static void MX_TIM5_Init(void)

{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */

  htim5.Instance = TIM5;

  htim5.Init.Prescaler = 0;

  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim5.Init.Period = 65535;

  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;

  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC1Filter = 0;

  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;

  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;

  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;

  sConfig.IC2Filter = 0;

  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)

  {

    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
}

/**

  * @brief TIM6 1ms timer for TA race_timer (8MHz / 8 / 1000 = 1 kHz)

  */

static void MX_TIM6_Init(void)

{

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim6.Instance = TIM6;

  htim6.Init.Prescaler = 7;

  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim6.Init.Period = 999;

  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
    Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)

    Error_Handler();
}

/**

  * @brief TIM7 Initialization Function

  * @param None

  * @retval None

  */

static void MX_TIM7_Init(void)

{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */

  htim7.Instance = TIM7;

  htim7.Init.Prescaler = 7;

  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim7.Init.Period = 65535;

  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)

  {

    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */
}

/**

  * @brief TIM8 Initialization Function

  * @param None

  * @retval None

  */

static void MX_TIM8_Init(void)

{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  TIM_OC_InitTypeDef sConfigOC = {0};

  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */

  htim8.Instance = TIM8;

  htim8.Init.Prescaler = 0;

  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;

  htim8.Init.Period = 399;

  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

  htim8.Init.RepetitionCounter = 0;

  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)

  {

    Error_Handler();
  }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)

  {

    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)

  {

    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;

  sConfigOC.Pulse = 0;

  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;

  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;

  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;

  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)

  {

    Error_Handler();
  }

  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)

  {

    Error_Handler();
  }

  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;

  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;

  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;

  sBreakDeadTimeConfig.DeadTime = 0;

  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;

  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;

  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;

  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

  HAL_TIM_MspPostInit(&htim8);
}

/**

  * @brief I2C1 Initialization Function (100 kHz, 7-bit addressing).
  */
static void MX_I2C1_Init(void) {
  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */
  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    Error_Handler();
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */
}

/**

  * @brief USART1 Initialization Function

  * @param None

  * @retval None

  */

static void MX_USART1_UART_Init(void)

{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */

  huart1.Instance = USART1;

  huart1.Init.BaudRate = 115200;

  huart1.Init.WordLength = UART_WORDLENGTH_8B;

  huart1.Init.StopBits = UART_STOPBITS_1;

  huart1.Init.Parity = UART_PARITY_NONE;

  huart1.Init.Mode = UART_MODE_TX_RX;

  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;

  huart1.Init.OverSampling = UART_OVERSAMPLING_16;

  if (HAL_UART_Init(&huart1) != HAL_OK)

  {

    Error_Handler();
  }

  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
}

/**

  * @brief GPIO Initialization Function

  * @param None

  * @retval None

  */

static void MX_GPIO_Init(void)

{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */

  __HAL_RCC_GPIOE_CLK_ENABLE();

  __HAL_RCC_GPIOA_CLK_ENABLE();

  __HAL_RCC_GPIOF_CLK_ENABLE();

  __HAL_RCC_GPIOG_CLK_ENABLE();

  __HAL_RCC_GPIOD_CLK_ENABLE();

  __HAL_RCC_GPIOC_CLK_ENABLE();

  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4,
                    GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_12 | GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pins : PE2 PE3 PE4 */

  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : PF11 */

  GPIO_InitStruct.Pin = GPIO_PIN_11;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PF12 PF13 PF14 PF15 */

  GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : PG0 */

  GPIO_InitStruct.Pin = GPIO_PIN_0;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : PG3 PG4 PG5 */

  GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_PULLUP;

  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* Configure PG12 buzzer and PG14 existing output. */

  GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_14;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Required buzzer output. Also configure PG12 as GPIO_Output in CubeMX. */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_12, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  // IR Sensor X1, X2, X3

  GPIO_InitStruct.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  // IR Sensor X4

  GPIO_InitStruct.Pin = GPIO_PIN_0;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**

  * @brief  This function is executed in case of error occurrence.

  * @retval None

  */

void Error_Handler(void)

{

  /* USER CODE BEGIN Error_Handler_Debug */

  /* User can add his own implementation to report the HAL error return state */

  __disable_irq();

  while (1)

  {
  }

  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT

/**

  * @brief  Reports the name of the source file and the source line number

  *         where the assert_param error has occurred.

  * @param  file: pointer to the source file name

  * @param  line: assert_param error line source number

  * @retval None

  */

void assert_failed(uint8_t *file, uint32_t line)

{

  /* USER CODE BEGIN 6 */

  /* User can add his own implementation to report the file name and line
     number,

     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */

  /* USER CODE END 6 */
}

#endif /* USE_FULL_ASSERT */
