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

#include <stdlib.h>
#include <string.h>
#include "exit_feedback.h"
#include "trial_keys.h"
#include "trial_log.h"
#include "race_timer.h"  /* TA-supplied library, NOT a local race_timer.c */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */

char msg[] = "KEY1 Pressed!\r\n";

#define LED_RED   0b00000100

#define LED_GREEN (LED_RED << 1)

#define LED_BLUE  (LED_RED << 2)

#define LED_WHITE   (LED_RED | LED_GREEN | LED_BLUE)

#define LED_YELLOW  (LED_RED | LED_GREEN)

#define LED_PURPLE  (LED_RED | LED_BLUE)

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
#define STRAIGHT_PWM 290
#define FAST_PWM 325
#define CRUISE_PEAK_PWM 355
#define CENTER_SCORE_MAX 120
#define INNER_SAMPLE_COST 12
#define EXIT_WINDOW_MS 32U
#define EXIT_EDGE_MAX_AGE_MS 120U
static int exit_side, exit_trim;
static uint32_t exit_edge_at, exit_center_at;
static uint8_t exit_centered, exit_counted;
/* Per-attempt diagnostics visible in CubeIDE Expressions after finishing. */
static volatile struct {
    uint32_t episodes, active_samples;
    int peak_pwm, layout_ready;
} corner_exit_stats;
/* Start inner-wheel reverse 4ms after strong bend detection (was 24ms).
   PIVOT still ends from IR line reacquisition, NOT from a fixed angle/time. */
#define PIVOT_AFTER_MS 4U
static uint32_t edge_since;
static int center_score, edge_side, cruise_pwm=STRAIGHT_PWM;
#define CURVE_PWM 330
#define ROLL_OUTER_PWM 345
#define ROLL_PAIR_LIMIT_MS 36U
#define ROLL_HOLD_MS 12
#define ROLL_COAST_MS 44
#define ROLL_PIVOT_MS 58U
static uint8_t rolling_pair;
#define SEARCH_PWM 300
/* TA's RaceTimer owns KEY1 timing, 1-second buzzer and OLED display.
   The finish detector is armed only AFTER departing the start stripe. */
#define FINISH_ARM_AFTER_MS 150U
/* Additional feature: select a lateral X coordinate while idle using KEY2/KEY3. */
#define ENABLE_COORDINATE_INPUT 1
#define COORDINATE_ERROR_STEP 10
static uint8_t timer_was_running = 0U;
static uint8_t finish_latched = 0U;
static uint8_t finish_armed = 0U;
static uint32_t run_started_at = 0U;
static int8_t requested_x = 0; /* -1 = left of line, 0 = center, +1 = right */
static FieldMode selected_mode=FIELD_SENSOR, run_mode=FIELD_SENSOR;
static uint8_t history[4];
static int last_side = 0, last_error = 0;
static uint32_t lost_since;
static uint8_t losing, seen_line;
static int out_left, out_right;
static int turn_side;
static uint32_t center_since;
static uint8_t centering;
#define REVERSE_PWM 250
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
#if (LEFT_REAR_PAIR_IS_34 != 0 && LEFT_REAR_PAIR_IS_34 != 1) || \
    (RIGHT_REAR_PAIR_IS_34 != 0 && RIGHT_REAR_PAIR_IS_34 != 1)
#error Rear wheel pair selector must be 0 or 1
#endif
static int applied_left, applied_right;
static uint32_t left_ready, right_ready;
/* 바깥 센서 입력을 6ms 확인한 뒤 회전을 확정한다.
   3샘플 다수결 필터는 유지하고 초기 반응만 2ms 앞당긴다. */
#define EDGE_CONFIRM_MS 6U
#define OPPOSITE_CONFIRM_MS 40U
#define AMBIGUOUS_LIMIT_MS 80U
static uint8_t candidate_edge;
static uint32_t candidate_since;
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
    if (!mask || mask==15) return mask;
    /* On 1110/0111 the outer sensor has already found a bend: retain
       the three-sensor footprint for a mild early correction. 1111 is
       handled as a finish marker in main() BEFORE entering this function. */
    if (mask==14U || mask==7U) return mask;
    /* Retain the central pair in other wide/noisy footprints. */
    if ((mask&6)==6) {

        return 6;
    }
    if (mask==10 || mask==5 || mask==9) {
        uint8_t best=0; int cost_best=1000;
        for(int i=0;i<4;i++) if(mask&(8U>>i)) {
            int e=10*(2*i-3);
            int cost=abs(e-(track_valid?tracked_error:0));
            if(turn_side && e*turn_side<0) cost+=65;
            if(!turn_side && (i==1 || i==2)) cost-=28;
            if(cost<cost_best) {cost_best=cost; best=8U>>i;}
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
void turn_on_led(int color) {
    GPIOE->ODR = (GPIOE->ODR & ~0x1CU) | color;
}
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
/* Brief zero-output interval before reversing either side. */
static int safe_side(int target, int *applied, uint32_t *ready) {
    uint32_t now=HAL_GetTick();
    if ((int32_t)(now-*ready)<0) return 0;
    if ((*applied>0 && target<0) || (*applied<0 && target>0)) {
        *applied=0; *ready=now+10U; return 0;
    }
    *applied=target; return target;
}
/* One logical PWM per side remains the default (Q4A behavior).
   corner_side < 0: left curve -> outer side RIGHT.
   corner_side > 0: right curve -> outer side LEFT.
   Optional rear assist is intentionally small and does NOT replace
   the left/right differential or the reversing inner motors. */
static void drive_internal(int left, int right, int corner_side) {
    out_left=left; out_right=right;
    if (SWAP_MOTOR_SIDES) {
        int temp=left; left=right; right=temp;
        corner_side=-corner_side;
    }
    left=safe_side(left,&applied_left,&left_ready);
    right=safe_side(right,&applied_right,&right_ready);
    int left_rear=left, right_rear=right;
#if REAR_CORNER_ASSIST
    if (corner_side>0 && left>0)
        left_rear=limit(left+REAR_BOOST_PWM,0,PWM_MAX);
    if (corner_side<0 && right>0)
        right_rear=limit(right+REAR_BOOST_PWM,0,PWM_MAX);
#else
    (void)corner_side;
#endif
#if LEFT_REAR_PAIR_IS_34
    motor_pair(&htim8,TIM_CHANNEL_2,TIM_CHANNEL_1,left);
    motor_pair(&htim8,TIM_CHANNEL_4,TIM_CHANNEL_3,left_rear);
#else
    motor_pair(&htim8,TIM_CHANNEL_2,TIM_CHANNEL_1,left_rear);
    motor_pair(&htim8,TIM_CHANNEL_4,TIM_CHANNEL_3,left);
#endif
#if RIGHT_REAR_PAIR_IS_34
    motor_pair(&htim1,TIM_CHANNEL_1,TIM_CHANNEL_2,right);
    motor_pair(&htim1,TIM_CHANNEL_3,TIM_CHANNEL_4,right_rear);
#else
    motor_pair(&htim1,TIM_CHANNEL_1,TIM_CHANNEL_2,right_rear);
    motor_pair(&htim1,TIM_CHANNEL_3,TIM_CHANNEL_4,right);
#endif
}
static void drive(int left,int right) {
    drive_internal(left,right,0);
}
static void motor_stop(void) { drive(0,0); }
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
    for (int i=0;i<4;i++) mask |= b[REVERSE_SENSOR_ORDER ? 3-i:i] << (3-i);
    return mask;
}
static uint8_t filtered_sensors(uint8_t raw) {
    uint8_t mask=0;
    for (int i=0;i<4;i++) {
        history[i] = ((history[i]<<1) | ((raw>>(3-i))&1U)) & 7U;
        uint8_t h=history[i];
        if (((h&1U)+((h>>1)&1U)+((h>>2)&1U))>=2U) mask |= 1U<<(3-i);
    }
    return mask;
}
/* Signed differential steering; negative PWM requests reverse. */
static void steer(int side, int inner, int outer) {
    if (side < 0) drive(inner, outer);
    else drive(outer, inner);
}
static void steer_strong_corner(int side, int inner, int outer) {
    if (side < 0) drive_internal(inner,outer,side);
    else drive_internal(outer,inner,side);
}
static void reset_center_pd(void) {
    center_filtered=0; center_previous=0; center_output=0;
    center_pd_valid=0;
}
/* Raw or filtered IR footprint: 0=center, +/-1=one coherent side,
   2=unusable, including no line, split tape and the start/finish stripe. */
static int footprint_side(uint8_t mask) {
    switch (mask) {
    case 6U: return 0;
    case 4U: case 8U: case 12U: case 14U: return -1;
    case 2U: case 1U: case 3U: case 7U: return 1;
    default: return 2;
    }
}
static void sample_corner_exit(uint8_t raw, uint8_t filtered, uint32_t now) {
    exit_trim=0;
    if (requested_x) return;
    int a=footprint_side(raw), b=footprint_side(filtered);
    int evidence=turn_side && a==turn_side && b==turn_side && (raw & filtered & 9U)
                 ? turn_side : 0;
    int forward=!a && !b && !turn_side && !exit_side && applied_left>0 &&
                applied_right>0 && abs(applied_left-applied_right)<=24;
    exit_feedback_sample(now,forward,evidence,applied_left,applied_right);
    corner_exit_stats.layout_ready=exit_feedback_ready();
    if (!finish_armed) return;
    if (evidence) {
        exit_side=evidence;
        exit_edge_at=now;
        exit_centered=exit_counted=0U;
        return;
    }
    if (!exit_side) return;
    if (now-exit_edge_at>EXIT_EDGE_MAX_AGE_MS || (a && a!=exit_side) ||
        (b && b!=exit_side) || (exit_centered && (a || b))) {
        exit_side=0;
        return;
    }
    if (a || b) return;
    if (!exit_centered) {
        exit_centered=1U;
        exit_center_at=now;
    }
    if (now-exit_center_at>=EXIT_WINDOW_MS) {
        exit_side=0;
        return;
    }
    exit_trim=exit_feedback_trim(now,exit_side,exit_center_at);
    if (exit_trim>0) {
        if (!exit_counted) ++corner_exit_stats.episodes;
        exit_counted=1U;
        ++corner_exit_stats.active_samples;
        if (exit_trim>corner_exit_stats.peak_pwm) corner_exit_stats.peak_pwm=exit_trim;
    }
}
static void drive_centered(int base, int pd) {
    /* After a left turn the left wheels are the inner pair. Give that
       side a little more forward PWM only while residual rotation agrees. */
    int differential=pd-exit_side*exit_trim;
    drive(base+differential,base-differential);
}
static void center_drive(int error, int base) {
    /* Setpoint is the BLACK-line position relative to the robot center.
       X=-1 (left of line) => line should be on the right (+10).
       This affects motor PWM; default X=0 preserves the original PD. */
    int desired_line_error = -COORDINATE_ERROR_STEP * (int)requested_x;
    int feedback_error = error - desired_line_error;
    if (!center_pd_valid) {
        center_filtered=feedback_error*16;
        center_previous=center_filtered;
        center_pd_valid=1;
    } else {
        center_filtered=(3*center_filtered+feedback_error*16)/4;
    }
    int u=(CENTER_KP*center_filtered +
           CENTER_KD*(center_filtered-center_previous))/16;
    center_previous=center_filtered;
    u=limit(u,-CENTER_LIMIT,CENTER_LIMIT);
    /* Limit abrupt changes in steering, not forward speed. */
    center_output+=limit(u-center_output,-6,6);
    drive_centered(base,center_output);
}
/* Score the physical samples before any ambiguous line is selected or
   the start stripe is converted into a center reading. */
static void update_cruise(uint8_t raw, uint8_t filtered) {
    int centered=raw==6U && filtered==6U;
    int overlapping_inner=(raw & filtered)!=0U && ((raw | filtered) & 9U)==0U;
    if (turn_side || !overlapping_inner || (requested_x && !centered)) {
        center_score=0;
        cruise_pwm=STRAIGHT_PWM;
        return;
    }
    center_score=limit(center_score+(centered ? 1 : -INNER_SAMPLE_COST),0,CENTER_SCORE_MAX);
    int target=STRAIGHT_PWM;
    if (requested_x) {
        /* The offset controller keeps the GTY ceiling and centered ramp. */
        if (center_score>=106) target=FAST_PWM;
        else if (center_score>=71) target=310;
        else if (center_score>=36) target=300;
    } else {
        if (center_score>=95) target=CRUISE_PEAK_PWM;
        else if (center_score>=55) target=330;
        else if (center_score>=25) target=310;
    }
    /* A single inner correction keeps most of the speed. Repeated ones
       spend confidence faster than centered samples can restore it. */
    cruise_pwm=limit(cruise_pwm+(centered ? 2 : -5),STRAIGHT_PWM,target);
}
/* Mode 11 tapers the inner wheel through a confirmed pair. 10 and 13
   retain their fixed rolling PWM and shorter release time. */
static int rolling_inner_pwm(uint32_t age, int returning_inward) {
    if (run_mode!=FIELD_PROGRESSIVE) return PWM_MIN;
    if (age>=ROLL_COAST_MS) return 0;
    int ramp=ROLL_COAST_MS-ROLL_HOLD_MS;
    int tightening=(int)age-ROLL_HOLD_MS;
    if (returning_inward) tightening-=8;
    return PWM_MIN*(ramp-limit(tightening,0,ramp))/ramp;
}
static void follow(uint8_t raw, uint8_t mask, uint32_t now) {
    if (!mask) {
        reset_center_pd();
        edge_side=0;
        centering=0;
        if (!losing) { losing=1; lost_since=now; }
        uint32_t elapsed=now-lost_since;
        int side=turn_side ? turn_side : (last_side ? last_side : 1);
        /* Keep the original recovery direction; do not sweep onto adjacent lanes. */
        turn_on_led(LED_RED);
        if (!turn_side && abs(tracked_error)<=10 && elapsed<24U) drive(230,230);
        else steer(side,ENABLE_REVERSE ? -REVERSE_PWM : 0,SEARCH_PWM);
        return;
    }
    losing=0; seen_line=1;
    static const int w[4]={-3,-1,1,3};
    int sum=0,n=0;
    for(int i=0;i<4;i++) if(mask&(8U>>i)) {sum+=w[i];n++;}
    int error=10*sum/n;
    tracked_error=error; track_valid=1;
    smooth_error=(3*smooth_error+error)/4;
    int mag=abs(error);
    int side=error<0?-1:1;
    /* 코너 주행 중에는 순간적인 센서 오차 부호로 복구 방향을 바꾸지 않는다. */
    if(error) last_side=turn_side ? turn_side : side;
    if(mag>=20 || turn_side) reset_center_pd();
    if(mag>=20) {
        int active_side=turn_side ? turn_side : side;
        uint8_t pair=active_side<0 ? 12U : 3U;
        uint8_t inner=active_side<0 ? 4U : 2U;
        if(edge_side!=active_side) {
            edge_side=active_side;
            edge_since=now;
            rolling_pair=(requested_x==0 && raw==pair && mask==pair);
        }
        if(!turn_side) turn_side=active_side;
        centering=0;
        turn_on_led(LED_YELLOW);
        /* The raw sample can return inward one cycle before the filter.
           Outer-only, missing or contradictory tape cancels rolling for
           this edge episode. A persistent pair also needs a tighter turn. */
        if(mask!=pair || (raw!=pair && raw!=inner && raw!=6U && raw!=(pair|6U)))
            rolling_pair=0U;
        uint32_t age=now-edge_since;
        uint32_t roll_limit=run_mode==FIELD_PROGRESSIVE ? ROLL_PIVOT_MS : ROLL_PAIR_LIMIT_MS;
        if(rolling_pair && age<roll_limit)
            steer_strong_corner(active_side,rolling_inner_pwm(age,raw!=pair),ROLL_OUTER_PWM);
        else if(age>=PIVOT_AFTER_MS)
            steer_strong_corner(active_side,ENABLE_REVERSE ? -REVERSE_PWM : 0,CURVE_PWM);
        else steer_strong_corner(active_side,0,CURVE_PWM);
    } else if(mag>0) {
        edge_side=0; centering=0;
        turn_on_led(LED_YELLOW);
        if(turn_side) {
            int correction=limit(abs(smooth_error)*3,12,42);
            uint8_t inner=turn_side<0 ? 4U : 2U;
            uint8_t wide=turn_side<0 ? 14U : 7U;
            /* Carry speed as the footprint comes back toward the center.
               Uncertain/disconnected footprints use the GTY correction. */
            int base=(requested_x==0 && raw==mask && (mask==inner || mask==wide)) ?
                     STRAIGHT_PWM : 270;
            steer(turn_side,base-correction,base+correction);
        } else {
            center_drive(error,cruise_pwm);
        }
    } else if(turn_side) {
        edge_side=0;
        if(!centering) {centering=1; center_since=now;}
        if(now-center_since>=10U) {
            turn_side=0; centering=0;
            drive_centered(STRAIGHT_PWM,0);
            turn_on_led(LED_GREEN);
        } else {
            if (exit_trim) drive_centered(265,0);
            else steer(turn_side,245,285);
            turn_on_led(LED_YELLOW);
        }
    } else {
        edge_side=0;
        center_drive(0,cruise_pwm);
        turn_on_led(LED_GREEN);
    }
    last_error=error;
}
/* Reset all run-specific history; prevents previous runs changing the next start. */
static void reset_tracking_for_start(uint32_t now) {
    if (run_mode==FIELD_EXIT) exit_feedback_start(now);
    exit_side=exit_trim=0;
    exit_centered=exit_counted=0U;
    corner_exit_stats.episodes=corner_exit_stats.active_samples=0U;
    corner_exit_stats.peak_pwm=0;
    corner_exit_stats.layout_ready=0;
    center_score=0; edge_since=now;
    edge_side=0; cruise_pwm=STRAIGHT_PWM;
    last_side=0; last_error=0; lost_since=now;
    losing=0; seen_line=0; out_left=0; out_right=0;
    turn_side=0; center_since=now; centering=0;
    applied_left=0; applied_right=0;
    left_ready=now; right_ready=now;
    candidate_edge=0; candidate_since=now;
    tracked_error=0; smooth_error=0; track_valid=0;
    reset_center_pd();
    finish_armed=0U;
    uint8_t initial=raw_sensors();
    for (int i=0; i<4; ++i)
        history[i]=(initial & (8U>>i)) ? 7U : 0U;
}
/* Single keys select X on release. Holding the chord selects a trial
   while stopped; a running attempt uses the mode latched at KEY1. */
static void update_idle_input(uint32_t now) {
    uint8_t k2=(HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_4)==GPIO_PIN_RESET);
    uint8_t k3=(HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_5)==GPIO_PIN_RESET);
    trial_keys_update(now,k2|(k3<<1),&selected_mode,&requested_x);
#if !ENABLE_COORDINATE_INPUT
    requested_x=0;
#endif
    if (requested_x<0) turn_on_led(LED_BLUE);
    else if (requested_x>0) turn_on_led(LED_RED);
    else if (selected_mode==FIELD_PROGRESSIVE) turn_on_led(LED_YELLOW);
    else if (selected_mode==FIELD_EXIT) turn_on_led(LED_PURPLE);
    else turn_on_led(LED_GREEN);
}
/* The RaceTimer library now performs finish timing, 1-s buzzer and OLED. */

/* USER CODE END 0 */

/**

  * @brief  The application entry point.

  * @retval int

  */

int main(void)
{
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
  if (HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1)!=HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_2)!=HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_3)!=HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_4)!=HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1)!=HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2)!=HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3)!=HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4)!=HAL_OK) Error_Handler();
  motor_stop();
  /* TIM6 IRQ priority 0/0 is explicitly required by the new TA notice. */
  HAL_NVIC_SetPriority(TIM6_IRQn,0U,0U);
  HAL_NVIC_EnableIRQ(TIM6_IRQn);
  /* RaceTimer_Init starts/manages the timing subsystem per TA API. */
  if (RaceTimer_Init(&htim6,&hi2c1)!=HAL_OK) Error_Handler();
  last_control=HAL_GetTick();
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    uint8_t timer_running = RaceTimer_IsRunning() ? 1U : 0U;
    uint32_t now=HAL_GetTick();

    /* The library, not this file, handles KEY1 and the timing state. */
    if (!timer_running) {
        int reversing=applied_left<0 || applied_right<0;
        motor_stop();
        if (timer_was_running && !finish_latched)
            trial_log_end(now,0,reversing,corner_exit_stats.episodes);
        timer_was_running=0U;
        finish_latched=0U;
        update_idle_input(now);
        trial_log_uart_idle();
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
        timer_was_running=1U;
        run_started_at=now;
        run_mode=selected_mode;
        trial_keys_lock();
        reset_tracking_for_start(now);
        trial_log_start(now,run_mode,requested_x);
        last_control=now-CONTROL_MS;
    }

    /* CHECK FINISH BEFORE filtering/steering. Do not smooth the TA's
       all-four-black requirement into a 2-sensor center reading. */
    uint8_t raw=raw_sensors();
    if (!finish_armed && (uint32_t)(now-run_started_at)>=FINISH_ARM_AFTER_MS &&
        raw!=0x0FU)
        finish_armed=1U;

    if (finish_armed && raw==0x0FU) {
        int reversing=applied_left<0 || applied_right<0;
        finish_latched=1U;
        RaceTimer_Finish();    /* Capture finish before changing motor outputs. */
        motor_stop();          /* The library never stops the motors itself. */
        trial_log_end(now,1,reversing,corner_exit_stats.episodes);
        continue;
    }

    if ((uint32_t)(now-last_control)<CONTROL_MS) continue;
    last_control=now;
    uint8_t mask=filtered_sensors(raw);
    trial_log_sample(now,mask==0U,applied_left<0 || applied_right<0);
    if (run_mode==FIELD_EXIT) sample_corner_exit(raw,mask,now);
    update_cruise(raw,mask);
    /* An all-black reading before arming should not trigger the turn logic. */
    if (raw==0x0FU || mask==0x0FU) mask=0x06U;
    mask=select_line(mask);

    int side=0;
    if(mask==8 || mask==12) side=-1;
    if(mask==1 || mask==3) side=1;
    if(turn_side<0 && mask==2) side=1;
    if(turn_side>0 && mask==4) side=-1;
    if(side && (!turn_side || side!=turn_side)) {
        if (run_mode==FIELD_PROGRESSIVE) rolling_pair=0U;
        reset_center_pd();
        uint32_t wait=turn_side ? OPPOSITE_CONFIRM_MS : EDGE_CONFIRM_MS;
        uint8_t direction_key=side<0?8:1;
        if(candidate_edge!=direction_key) {
            candidate_edge=direction_key;
            candidate_since=now;
        }
        if((uint32_t)(now-candidate_since)<wait) {
            if(turn_side) steer(turn_side,200,280);
            else if(track_valid && abs(tracked_error)<=10) drive(230,230);
            else if(side<0) drive(200,280);
            else drive(280,200);
            continue;
        }
        /* 반대 방향 후보는 확인 시간이 지난 뒤에만 코너 상태에 반영한다. */
        if(turn_side && side!=turn_side) {
            turn_side=side;
            edge_side=0;
            centering=0U;
        }
        candidate_edge=0U;
    } else candidate_edge=0;
    if(raw!=6 && mask==6) {
        reset_center_pd();
    }
    follow(raw,mask,now);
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

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK

                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;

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

  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();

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
static void MX_I2C1_Init(void)
{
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
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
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

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */

  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_12|GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pins : PE2 PE3 PE4 */

  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4;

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

  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : PG0 */

  GPIO_InitStruct.Pin = GPIO_PIN_0;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_NOPULL;

  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : PG3 PG4 PG5 */

  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

  GPIO_InitStruct.Pull = GPIO_PULLUP;

  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* Configure PG12 buzzer and PG14 existing output. */

  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_14;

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

  /* User can add his own implementation to report the file name and line number,

     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */

  /* USER CODE END 6 */

}

#endif /* USE_FULL_ASSERT */
