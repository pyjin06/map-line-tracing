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
#include "race_timer.h"  /* TA-supplied library, NOT a local race_timer.c */
#include "trial_keys.h"
#include "run_trace.h"
#include "encoder_turn.h"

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
#define SPRINT_SAMPLE_MS 1U
#define OFFSET_SAMPLE_MS 2U
#define PWM_MAX 399
#define PWM_MIN 200 /* minimum moving PWM, verify on floor */
#define STRAIGHT_PWM 290
#define FAST_PWM 325
/* CCW from the stripe down the left straight. A phase names the last
   landmark seen by both raw and filtered IR, not a scheduled manoeuvre. */
typedef enum {
    START_STRAIGHT, BOTTOM_LEFT_BENDS, LOWER_RIGHT_HAIRPIN,
    LOWER_S_EXIT, RIGHT_STRAIGHT, UPPER_S_ENTRY, UPPER_RIGHT_HAIRPIN,
    TOP_LEFT_BEND, HOME_STRAIGHT, SENSOR_ONLY
} CoursePhase;
static CoursePhase course_phase;
static uint32_t phase_since, last_line_at;
static unsigned landmark_votes, center_credit;
#define LANDMARK_HOLD_MS 24U
#define LANDMARK_SPACING_MS 180U
#define PHASE_TIMEOUT_MS 6000U
#define LOST_MAP_MS 80U
#define MAIN_STRAIGHT_PWM 355
#define RIGHT_STRAIGHT_PWM 340
#define CENTER_CREDIT_MAX 8U
#define ROLL_PAIR_MS 16U
static uint8_t rolling_entry;
/* Start inner-wheel reverse 4ms after strong bend detection (was 24ms).
   PIVOT still ends from IR line reacquisition, NOT from a fixed angle/time. */
#define PIVOT_AFTER_MS 4U
static uint32_t straight_since, edge_since;
static int straight_active, edge_side, cruise_pwm=STRAIGHT_PWM;
#define CURVE_PWM 330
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
static FieldMode selected_mode=FIELD_ENCODER_TURN, run_mode=FIELD_ENCODER_TURN;
static EncoderTurn encoder_turn;
static TraceRow sample_rows[TRACE_SAMPLE_ROWS], event_rows[TRACE_EVENT_ROWS];
static TraceRing trace_samples={sample_rows,TRACE_SAMPLE_ROWS,0,0,0};
static TraceRing trace_events={event_rows,TRACE_EVENT_ROWS,0,0,0};
static uint32_t trace_last_sample, trace_duration;
static uint8_t trace_last_ir, trace_last_flags, trace_last_phase;
static int8_t trace_x;
static const char *trace_end_reason;
static uint16_t trace_sample_read, trace_event_read;
static uint8_t trace_exporting, trace_aborted, trace_key_held;
static uint32_t trace_key_at, trace_key_sample;
static int curve_memory;
static uint8_t previous_raw, older_raw;
static int last_side = 0, last_error = 0;
static uint32_t lost_since;
static uint8_t losing, seen_line;
static int out_left, out_right;
static int turn_side;
static uint32_t center_since;
static uint8_t centering;
#define REVERSE_PWM 250
#define ARC_REVERSE_PWM 280
#define CORNER_ENTRY_MS 24U
#define CORNER_CONFIRM_MS 4U
#define PAIR_REVERSE_PWM 150
static int spin_side; /* -1 left, +1 right, 0 tracking forward */
static int corner_inner_pwm;
static uint8_t corner_footprint;
static uint32_t footprint_since;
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
    /* Keep the turn-side pair when the distant sensor sees another lane.
       Prior rightward tracking can identify the upper pocket on entry. */
    if (run_mode==FIELD_MAP_05) {
        if (mask==11U && turn_side>0 &&
            (course_phase==LOWER_RIGHT_HAIRPIN || course_phase==UPPER_RIGHT_HAIRPIN))
            return 3U;
    } else if (mask==13U && turn_side<0) return 12U;
    else if (mask==11U && (turn_side>0 ||
        (turn_side==0 && tracked_error>0 &&
         (course_phase==UPPER_S_ENTRY || course_phase==UPPER_RIGHT_HAIRPIN))))
        return 3U;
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
    uint32_t f=GPIOF->IDR, g=GPIOG->IDR;
    uint8_t mask=((f & GPIO_PIN_14) ? 8U : 0U) |
                 ((f & GPIO_PIN_13) ? 4U : 0U) |
                 ((f & GPIO_PIN_15) ? 2U : 0U) |
                 ((g & GPIO_PIN_0)  ? 1U : 0U);
    if (BLACK_LEVEL==GPIO_PIN_RESET) mask^=15U;
#if REVERSE_SENSOR_ORDER
    mask=((mask & 8U)>>3) | ((mask & 4U)>>1) | ((mask & 2U)<<1) | ((mask & 1U)<<3);
#endif
    return mask;
}
static uint8_t filtered_sensors(uint8_t raw) {
    /* Bitwise majority across three samples for all four sensors. */
    uint8_t mask=(raw & previous_raw) | (older_raw & (raw | previous_raw));
    older_raw=previous_raw;
    previous_raw=raw;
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
    drive(base+center_output,base-center_output);
}
static void enter_phase(CoursePhase phase, uint32_t now) {
    course_phase=phase;
    phase_since=now;
    landmark_votes=0U;
    center_credit=0U;
}
/* Ignore split footprints when locating the car. An outer sensor plus
   a contiguous cluster provides bend evidence independently of steering. */
static int bend_direction(uint8_t mask) {
    switch (mask) {
    case 8U: case 12U: case 14U: return -1;
    case 1U: case 3U: case 7U: return 1;
    default: return 0;
    }
}
static void update_course(uint8_t raw, uint8_t filtered, uint32_t now, unsigned sample_ms) {
    if (course_phase==SENSOR_ONLY) return;
    if (raw && filtered) last_line_at=now;
    if (now-last_line_at>=LOST_MAP_MS || now-phase_since>=PHASE_TIMEOUT_MS) {
        enter_phase(SENSOR_ONLY,now);
        return;
    }
    /* All three mapped straights lead into a left bend or the stripe. */
    if ((course_phase==START_STRAIGHT || course_phase==RIGHT_STRAIGHT || course_phase==HOME_STRAIGHT) &&
        turn_side>0 && edge_side>0 && now-edge_since>=24U &&
        bend_direction(raw)>0 && bend_direction(filtered)>0) {
        enter_phase(SENSOR_ONLY,now);
        return;
    }
    if (!finish_armed || now-phase_since<LANDMARK_SPACING_MS) return;

    CoursePhase next;
    int expected=0;
    unsigned required=LANDMARK_HOLD_MS/sample_ms;
    switch (course_phase) {
    case START_STRAIGHT:      expected=-1; next=BOTTOM_LEFT_BENDS; break;
    case BOTTOM_LEFT_BENDS:   expected=1;  next=LOWER_RIGHT_HAIRPIN; break;
    case LOWER_RIGHT_HAIRPIN: expected=-1; next=LOWER_S_EXIT; break;
    case LOWER_S_EXIT:        required=160U/sample_ms; next=RIGHT_STRAIGHT; break;
    case RIGHT_STRAIGHT:      expected=-1; next=UPPER_S_ENTRY; break;
    case UPPER_S_ENTRY:       expected=1;  next=UPPER_RIGHT_HAIRPIN; break;
    case UPPER_RIGHT_HAIRPIN: expected=-1; next=TOP_LEFT_BEND; break;
    case TOP_LEFT_BEND:       required=360U/sample_ms; next=HOME_STRAIGHT; break;
    /* A short straight across the top can look like the home straight.
       Revoke the hint if the remaining left bend is subsequently seen. */
    case HOME_STRAIGHT:       expected=-1; next=TOP_LEFT_BEND; break;
    default: return;
    }
    int matches=expected ? bend_direction(raw)==expected && bend_direction(filtered)==expected
                         : raw==6U && filtered==6U && !turn_side;
    if (matches) {
        if (++landmark_votes>=required) enter_phase(next,now);
    } else {
        landmark_votes=landmark_votes>2U ? landmark_votes-2U : 0U;
    }
}
static int straight_speed_limit(void) {
    if (!finish_armed || requested_x) return FAST_PWM;
    if (course_phase==START_STRAIGHT || course_phase==HOME_STRAIGHT) return MAIN_STRAIGHT_PWM;
    if (course_phase==RIGHT_STRAIGHT) return RIGHT_STRAIGHT_PWM;
    return FAST_PWM;
}
/* Heading uses the raw footprint to react sooner than the majority filter. */
static int sprint_position(uint8_t mask) {
    if (mask==14U) return -14;
    if (mask==7U) return 14;
    static const int position[4]={-30,-10,10,30};
    int sum=0, count=0;
    for (unsigned i=0; i<4U; ++i) {
        if (mask & (8U>>i)) {
            sum+=position[i];
            ++count;
        }
    }
    return count ? sum/count : 0;
}

/* Only use a real outer cluster for counter-rotation. The split footprints
   accepted by select_line can also represent the upper pocket beside home. */
static int corner_cluster(uint8_t input, uint8_t selected) {
    if (input!=selected && !(input==11U && selected==3U) &&
                           !(input==13U && selected==12U)) return 0;
    return bend_direction(selected);
}

/* A matched outer pair can be a steady arc. Holding equal/opposite
   PWM there turns the chassis but supplies little forward drive. */
static int corner_drive_inner(uint8_t raw, uint8_t filtered, int side, uint32_t now) {
    uint8_t edge=side<0 ? 8U : 1U;
    uint8_t pair=side<0 ? 12U : 3U;
    uint8_t wide=side<0 ? 14U : 7U;
    if (edge_side!=side) {
        edge_side=side;
        edge_since=now;
        corner_footprint=0;
        corner_inner_pwm=raw==wide ? -ARC_REVERSE_PWM : -PWM_MAX;
    }
    uint8_t agreed=raw==filtered ? raw : 0U;
    if (corner_footprint!=agreed) {
        corner_footprint=agreed;
        footprint_since=now;
    }
    /* Keep 19's immediate full turn when the edge is far out, including
       the split footprint beside the return straight. */
    if (raw==edge || raw==(uint8_t)(pair | (side<0 ? 1U : 8U))) {
        corner_inner_pwm=-PWM_MAX;
    } else if (now-footprint_since>=CORNER_CONFIRM_MS) {
        if (agreed==wide) {
            corner_inner_pwm=PWM_MIN;
        } else if (agreed==pair) {
            corner_inner_pwm=now-edge_since<CORNER_ENTRY_MS ? -PWM_MAX : -PAIR_REVERSE_PWM;
        }
    }
    return corner_inner_pwm;
}

static void sprint_follow(uint8_t raw, uint8_t filtered, uint32_t now) {
    uint8_t near_mask=select_line(filtered);
    uint8_t ahead_mask=select_line(raw);
    if (!near_mask && !ahead_mask) {
        spin_side=0;
        centering=0U;
        edge_side=0;
        if (!losing) { losing=1U; lost_since=now; }
        int side=turn_side ? turn_side : last_side;
        uint32_t lost_age=now-lost_since;
        turn_on_led(LED_RED);
        if (!side && lost_age<8U) drive(PWM_MAX,PWM_MAX);
        else steer(side ? side : 1, lost_age<12U ? 0 : -REVERSE_PWM, SEARCH_PWM);
        return;
    }

    losing=0U;
    int near=sprint_position(near_mask ? near_mask : ahead_mask);
    int ahead=sprint_position(ahead_mask ? ahead_mask : near_mask);
    int outer=corner_cluster(raw,ahead_mask);
    int filtered_outer=corner_cluster(filtered,near_mask);
    /* First sample of a clear centre-to-edge pair: unload the inner
       wheel immediately while the majority filter confirms the bend. */
    if (!spin_side && filtered==6U && (raw==12U || raw==3U)) {
        int side=raw==12U ? -1 : 1;
        tracked_error=side*20;
        last_side=side;
        track_valid=1U;
        centering=0U;
        edge_side=0;
        steer(side,PWM_MIN/2,PWM_MAX);
        turn_on_led(LED_YELLOW);
        return;
    }
    /* A front outer pair plus independent same-side filtered evidence can
       start the spin. A lone outer sensor must be confirmed by the filter. */
    if (outer && near_mask && outer*near>0 &&
        (outer==filtered_outer || (abs(ahead)==20 && near_mask==filtered))) {
        spin_side=outer;
    } else if (spin_side && (!raw || (ahead*spin_side<0) ||
               (!outer && filtered_outer!=spin_side) ||
               (outer && outer!=spin_side))) {
        spin_side=0;
    }
    if (spin_side) {
        int inner=corner_drive_inner(raw,filtered,spin_side,now);
        turn_side=last_side=spin_side;
        tracked_error=ahead;
        track_valid=1U;
        centering=0U;
        steer(spin_side,inner,PWM_MAX);
        turn_on_led(LED_YELLOW);
        return;
    }
    edge_side=0;
    /* A single sample across the line cannot flip a confirmed direction.
       Change direction as soon as raw and filtered readings agree. */
    if (near*ahead>0 && (abs(near)>=14 || abs(ahead)>=14))
        turn_side=near<0 ? -1 : 1;
    if (near*ahead<0) ahead=near;
    if (!near && !ahead) {
        if (!centering) { centering=1U; center_since=now; }
        if (now-center_since>=8U) {
            turn_side=0;
        }
    } else centering=0U;

    int position=(near+2*ahead)/3;
    tracked_error=position;
    track_valid=1U;
    if (!position) {
        edge_side=0;
        drive(PWM_MAX,PWM_MAX);
        turn_on_led(LED_GREEN);
        return;
    }

    int side=position<0 ? -1 : 1;
    last_side=side;
    int lookahead=limit(abs(ahead)-abs(near),0,12);
    int cut=13*abs(position)+3*lookahead;
    if (ahead>=14 && near>0 &&
        (course_phase==UPPER_S_ENTRY || course_phase==UPPER_RIGHT_HAIRPIN))
        cut+=35;
    int inner=PWM_MAX-limit(cut,0,PWM_MAX);
    steer(side,inner,PWM_MAX);
    turn_on_led(LED_YELLOW);
}

/* Raw IR, ordered left to right (bit 3 to bit 0). This benchmark requests
   the maximum wheel differential even for a single inner-sensor error. */
static void max_response_follow(uint8_t raw, uint32_t now) {
    int side;
    switch (raw) {
    case 0U:
        if (!losing) { losing=1U; lost_since=now; }
        side=last_side;
        if (!side && now-lost_since>=8U) side=1;
        break;
    case 8U: case 4U: case 12U: case 14U: case 13U:
        side=-1; break;
    case 1U: case 2U: case 3U: case 7U: case 11U:
        side=1; break;
    /* Separated hits: prefer the last direction. With no history use
       the inner sensor if exactly one inner sensor sees the line. */
    case 5U:  side=last_side ? last_side : -1; break;
    case 10U: side=last_side ? last_side : 1; break;
    case 9U:  side=last_side; break;
    default:  side=0; break; /* centre pair or unarmed start stripe */
    }
    if (raw) {
        losing=0U;
        if (side) last_side=side;
    }
    if (side) steer(side,-PWM_MAX,PWM_MAX);
    else drive(PWM_MAX,PWM_MAX);
    turn_on_led(!raw ? LED_RED : side ? LED_YELLOW : LED_GREEN);
}

static void read_wheel_counts(uint16_t wheel[4]) {
    wheel[0]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    wheel[1]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    wheel[2]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    wheel[3]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim5);
}

static void encoder_turn_follow(uint8_t raw, uint32_t now) {
    if (now-encoder_turn.sampled_at>=TURN_SAMPLE_MS) {
        uint16_t wheel[4];
        read_wheel_counts(wheel);
        encoder_turn_sample(&encoder_turn,wheel,now);
    }
    EncoderTurnCommand cmd=encoder_turn_command(&encoder_turn,raw,now);
    steer(cmd.side,cmd.inner,cmd.outer);
    turn_on_led(!raw ? LED_RED : cmd.side ? LED_YELLOW : LED_GREEN);
}

/* Both new modes get the same sensor samples and outside-wheel power.
   Forward PD turns by reducing inside drive. Adaptive curve accumulates
   persistent same-side error and can cross into counter-rotation. */
static void experimental_follow(uint8_t raw, uint8_t filtered, uint32_t now) {
    if (!(raw | filtered)) {
        if (!losing) { losing=1U; lost_since=now; }
        curve_memory=0;
        int side=last_side ? last_side : 1;
        if (!last_side && now-lost_since<8U) drive(PWM_MAX,PWM_MAX);
        else steer(side,now-lost_since<12U ? 0 : -REVERSE_PWM,SEARCH_PWM);
        turn_on_led(LED_RED);
        return;
    }
    losing=0U;
    int sensed=sprint_position(select_line(filtered ? filtered : raw));
    int lead=sprint_position(select_line(raw ? raw : filtered));
    int demand;
    if (run_mode==FIELD_FORWARD_PD) {
        /* Raw minus majority-filtered position is the short-term trend. */
        demand=limit(14*lead+6*(lead-sensed),-(PWM_MAX-80),PWM_MAX-80);
    } else {
        /* Integrate only agreeing evidence. Clear old curvature on a sign
           change so the next half of an S bend starts in its own direction. */
        if (raw && filtered && sensed*lead>0) {
            if (curve_memory*lead<0) curve_memory=0;
            curve_memory=limit(curve_memory+lead/4,-500,500);
        } else if (!lead || curve_memory*lead<0) {
            curve_memory=limit(curve_memory,-240,240);
            curve_memory-=limit(curve_memory,-8,8);
        }
        demand=limit(10*lead+curve_memory,-2*PWM_MAX,2*PWM_MAX);
    }
    tracked_error=lead;
    track_valid=1U;
    if (lead) last_side=lead<0 ? -1 : 1;
    if (raw && filtered && lead*sensed>0 && abs(lead)>=14)
        turn_side=last_side;
    else if (!lead && !sensed && !curve_memory) turn_side=0;
    steer(demand<0 ? -1 : 1,PWM_MAX-abs(demand),PWM_MAX);
    turn_on_led(demand ? LED_YELLOW : LED_GREEN);
}

static void follow(uint8_t raw, uint8_t mask, uint32_t now) {
    if (!mask) {
        reset_center_pd();
        straight_active=0; cruise_pwm=STRAIGHT_PWM; edge_side=0;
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
    if(mag>=20 || turn_side) {reset_center_pd(); straight_active=0; cruise_pwm=STRAIGHT_PWM;}
    if(mag>=20) {
        int active_side=turn_side ? turn_side : side;
        if(edge_side!=active_side) {
            edge_side=active_side;
            edge_since=now;
            rolling_entry=(course_phase==BOTTOM_LEFT_BENDS && active_side<0);
        }
        if(!turn_side) turn_side=active_side;
        centering=0;
        turn_on_led(LED_YELLOW);
        /* Quick-turn: strong turn while outer IR stays on the line.
           Reduces forward overrun on tight radius corners without increasing
           speed everywhere. Existing motor polarity deadtime is preserved. */
        /* The bottom outside bends allow a rolling entry while both left
           sensors still see tape. An outer-only reading ends it immediately. */
        if (raw!=12U || mask!=12U || course_phase!=BOTTOM_LEFT_BENDS)
            rolling_entry=0U;
        if (rolling_entry && now-edge_since<ROLL_PAIR_MS)
            steer_strong_corner(active_side,PWM_MIN,CURVE_PWM);
        else if(now-edge_since>=PIVOT_AFTER_MS)
            steer_strong_corner(active_side,ENABLE_REVERSE ? -REVERSE_PWM : 0,CURVE_PWM);
        else steer_strong_corner(active_side,0,CURVE_PWM);
    } else if(mag>0) {
        edge_side=0; centering=0;
        turn_on_led(LED_YELLOW);
        if(turn_side) {
            int correction=limit(abs(smooth_error)*3,12,42);
            steer(turn_side,270-correction,270+correction);
        } else {
            straight_active=0;
            cruise_pwm=STRAIGHT_PWM;
            center_drive(error,cruise_pwm);
        }
    } else if(turn_side) {
        edge_side=0;
        if(!centering) {centering=1; center_since=now;}
        if(now-center_since>=10U) {
            turn_side=0; centering=0;
            drive(STRAIGHT_PWM,STRAIGHT_PWM);
            turn_on_led(LED_GREEN);
        } else {
            steer(turn_side,245,285);
            turn_on_led(LED_YELLOW);
        }
    } else {
        edge_side=0;
        if(!straight_active) {straight_active=1; straight_since=now;}
        uint32_t stable=now-straight_since;
        int target=stable>=210U?FAST_PWM:stable>=140U?310:stable>=70U?300:STRAIGHT_PWM;
        int map_limit=straight_speed_limit();
        if (map_limit>FAST_PWM && stable>=100U) target=map_limit;
        cruise_pwm=limit(cruise_pwm+2,STRAIGHT_PWM,target);
        center_drive(0,cruise_pwm);
        turn_on_led(LED_GREEN);
    }
    last_error=error;
}
/* Reset all run-specific history; prevents previous runs changing the next start. */
static void reset_tracking_for_start(uint32_t now) {
    curve_memory=0;
    spin_side=0;
    enter_phase(requested_x ? SENSOR_ONLY : START_STRAIGHT,now);
    last_line_at=now;
    rolling_entry=0U;
    straight_since=now; edge_since=now; straight_active=0;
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
    older_raw=previous_raw=raw_sensors();
    if (run_mode==FIELD_ENCODER_TURN && !requested_x) {
        uint16_t wheel[4];
        read_wheel_counts(wheel);
        encoder_turn_reset(&encoder_turn,wheel,now);
    }
}
/* Idle-time optional input: KEY2 cycles X=-1,0,+1; KEY3 resets X=0.
   PE LEDs indicate the selected input. The motor PD uses this setpoint. */
static void update_coordinate_input(uint32_t now) {
    uint8_t k2=(HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_4)==GPIO_PIN_RESET);
    uint8_t k3=(HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_5)==GPIO_PIN_RESET);
    trial_keys_update(now,k2|(k3<<1),&selected_mode,&requested_x);
#if !ENABLE_COORDINATE_INPUT
    requested_x=0;
#endif
    if (requested_x<0) turn_on_led(LED_BLUE);
    else if (requested_x>0) turn_on_led(LED_RED);
    else if (selected_mode==FIELD_ENCODER_TURN)
        turn_on_led((now%700U)<510U ? LED_GREEN|LED_BLUE : 0);
    else {
        static const uint8_t colors[FIELD_MODE_COUNT]={
            [FIELD_MAP_05]=LED_GREEN, [FIELD_CARRY_20]=LED_YELLOW,
            [FIELD_MAX_21]=LED_PURPLE, [FIELD_FORWARD_PD]=LED_GREEN|LED_BLUE,
            [FIELD_ADAPTIVE_CURVE]=LED_WHITE
        };
        turn_on_led(colors[selected_mode]);
    }
}
static void start_trace(uint32_t now) {
    trace_clear(&trace_samples);
    trace_clear(&trace_events);
    trace_last_sample=now-TRACE_PERIOD_MS;
    trace_last_ir=0xFFU;
    trace_x=requested_x;
    trace_end_reason=NULL;
    trace_exporting=0;
    trace_key_held=0;
    trace_key_sample=now-1U;
}

static void record_trace(uint8_t raw, uint32_t now, int final) {
    int req_left=SWAP_MOTOR_SIDES ? out_right : out_left;
    int req_right=SWAP_MOTOR_SIDES ? out_left : out_right;
    uint8_t flags=finish_armed ? TRACE_ARMED : 0;
    if (req_left && !applied_left) flags|=TRACE_LEFT_DEADTIME;
    if (req_right && !applied_right) flags|=TRACE_RIGHT_DEADTIME;
    uint8_t phase=0xFFU;
    if (!trace_x && run_mode==FIELD_ENCODER_TURN) {
        phase=encoder_turn.phase;
        if (encoder_turn.feedback) flags|=TRACE_TURN_FEEDBACK;
    }

    int regular=now-trace_last_sample>=TRACE_PERIOD_MS;
    int changed=final || raw!=trace_last_ir || flags!=trace_last_flags || phase!=trace_last_phase;
    if (!regular && !changed) return;

    TraceRow row={
        .ms=now-run_started_at,
        .pwm={req_left,req_right,limit(applied_left,-PWM_MAX,PWM_MAX),
              limit(applied_right,-PWM_MAX,PWM_MAX)},
        .ir=raw, .bend=phase, .flags=flags
    };
    read_wheel_counts(row.encoder);
    if (regular) {
        trace_append(&trace_samples,&row);
        trace_last_sample=now;
    }
    if (changed) {
        trace_append(&trace_events,&row);
        trace_last_ir=raw;
        trace_last_flags=flags;
        trace_last_phase=phase;
    }
}

static void end_trace(const char *reason, uint8_t raw, uint32_t now) {
    record_trace(raw,now,1);
    trace_duration=now-run_started_at;
    trace_end_reason=reason;
}

/* If the car misses the stripe, KEY3 saves a stopped run without claiming a
   finish. The TA library has no cancel operation, so remain stopped until reset. */
static int trace_stop_requested(uint32_t now) {
    if (GPIOG->IDR & GPIO_PIN_5) {
        trace_key_held=0;
        return 0;
    }
    if (!trace_key_held) {
        trace_key_at=now;
        trace_key_held=1;
    }
    return now-trace_key_at>=800U;
}

/* Called after motor_stop only. Send at most one row per main loop so KEY1
   and OLED servicing continue between rows. A new start cancels the export. */
static void service_trace_uart(void) {
    static const char *const mode_names[FIELD_MODE_COUNT]={
        [FIELD_MAP_05]="map05", [FIELD_CARRY_20]="carry20", [FIELD_MAX_21]="purple22",
        [FIELD_ENCODER_TURN]="encoder27",
        [FIELD_FORWARD_PD]="forward_pd", [FIELD_ADAPTIVE_CURVE]="adaptive_curve"
    };
    char line[224];
    uint8_t command;
    int length;
    if (HAL_UART_Receive(&huart1,&command,1U,0U)==HAL_OK &&
        (command=='d' || command=='D')) {
        trace_exporting=trace_end_reason!=NULL;
        trace_sample_read=trace_event_read=0;
        length=trace_exporting ? snprintf(line,sizeof(line),
            "# RACE_TRACE v1 mode=%s x=%d stop=%s elapsed_ms=%lu dropped_s=%lu dropped_e=%lu\r\n"
            "ms,kind,ir,req_l,req_r,out_l,out_r,tim2,tim3,tim4,tim5,bend,flags\r\n",
            trace_x ? "offset05" : mode_names[run_mode],trace_x,trace_end_reason,
            (unsigned long)trace_duration,(unsigned long)trace_samples.overwritten,
            (unsigned long)trace_events.overwritten)
            : snprintf(line,sizeof(line),"# NO_RUN\r\n");
    } else if (trace_exporting) {
        const TraceRow *s=trace_read(&trace_samples,trace_sample_read);
        const TraceRow *e=trace_read(&trace_events,trace_event_read);
        if (!s && !e) {
            trace_exporting=0;
            length=snprintf(line,sizeof(line),"# END\r\n");
        } else {
            int sample=s && (!e || s->ms<=e->ms);
            const TraceRow *row=sample ? s : e;
            if (sample) ++trace_sample_read;
            else ++trace_event_read;
            length=snprintf(line,sizeof(line),"%lu,%c,%u,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u\r\n",
                (unsigned long)row->ms,sample ? 'S' : 'E',(unsigned)row->ir,
                row->pwm.requested_left,row->pwm.requested_right,row->pwm.applied_left,row->pwm.applied_right,
                (unsigned)row->encoder[0],(unsigned)row->encoder[1],
                (unsigned)row->encoder[2],(unsigned)row->encoder[3],(unsigned)row->bend,(unsigned)row->flags);
        }
    } else return;

    if (length>0 && (unsigned)length<sizeof(line))
        HAL_UART_Transmit(&huart1,(uint8_t *)line,(uint16_t)length,25U);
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
  uint8_t last_sprint_mask=0xFFU;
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
    if (trace_aborted || !timer_running) {
        motor_stop();
        if (timer_was_running && !trace_end_reason) end_trace("TIMER_STOP",raw_sensors(),now);
        timer_was_running=0U;
        finish_latched=0U;
        if (trace_aborted) turn_on_led(LED_WHITE);
        else update_coordinate_input(now);
        service_trace_uart();
        continue;
    }
    /* Guard against unexpected library behavior after Finish():
       never resume motion until IsRunning() first reports false. */
    if (finish_latched) {
        motor_stop();
        continue;
    }

    /* A rising edge of the library's running flag marks a new attempt. */
    unsigned sample_ms=(requested_x || selected_mode==FIELD_MAP_05) ? OFFSET_SAMPLE_MS : SPRINT_SAMPLE_MS;
    if (!timer_was_running) {
        run_mode=selected_mode;
        trial_keys_lock();
        last_sprint_mask=0xFFU;
        timer_was_running=1U;
        run_started_at=now;
        reset_tracking_for_start(now);
        start_trace(now);
        last_control=now-sample_ms;
    }

    /* CHECK FINISH BEFORE filtering/steering. Do not smooth the TA's
       all-four-black requirement into a 2-sensor center reading. */
    uint8_t raw=raw_sensors();
    if (!finish_armed && (uint32_t)(now-run_started_at)>=FINISH_ARM_AFTER_MS &&
        raw!=0x0FU)
        finish_armed=1U;

    if (finish_armed && raw==0x0FU) {
        finish_latched=1U;
        RaceTimer_Finish();    /* Capture finish before changing motor outputs. */
        motor_stop();          /* The library never stops the motors itself. */
        end_trace("FINISH_CALL",raw,now);
        continue;
    }

    if (trace_key_sample!=now) {
        trace_key_sample=now;
        if (trace_stop_requested(now)) {
            trace_aborted=1U;
            motor_stop();
            end_trace("KEY3_STOP",raw,now);
            continue;
        }
    }

    if (!requested_x && (run_mode==FIELD_MAX_21 || run_mode==FIELD_ENCODER_TURN)) {
        if (raw!=last_sprint_mask || now!=last_control) {
            last_sprint_mask=raw;
            last_control=now;
            if (run_mode==FIELD_ENCODER_TURN) encoder_turn_follow(raw,now);
            else max_response_follow(raw,now);
            record_trace(raw,now,0);
        }
        continue;
    }
    if ((uint32_t)(now-last_control)<sample_ms) continue;
    last_control=now;
    uint8_t mask=filtered_sensors(raw);
    update_course(raw,mask,now,sample_ms);
    /* An all-black reading before arming should not trigger the turn logic. */
    if (raw==0x0FU || mask==0x0FU) mask=0x06U;
    if (!requested_x && run_mode!=FIELD_MAP_05) {
        uint8_t steering_raw=raw==0x0FU ? 0x06U : raw;
        if (run_mode==FIELD_CARRY_20) sprint_follow(steering_raw,mask,now);
        else experimental_follow(steering_raw,mask,now);
        record_trace(raw,now,0);
        continue;
    }
    mask=select_line(mask);

    int side=0;
    if(mask==8 || mask==12) side=-1;
    if(mask==1 || mask==3) side=1;
    if(turn_side<0 && mask==2) side=1;
    if(turn_side>0 && mask==4) side=-1;
    if(side && (!turn_side || side!=turn_side)) {
        reset_center_pd();
        straight_active=0; cruise_pwm=STRAIGHT_PWM;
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
            record_trace(raw,now,0);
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
    /* On a mapped straight, four isolated inner-sensor samples can spend
       a full reserve. Only centered samples earn it back. Keep steering
       during the correction and hold the existing speed for those samples. */
    if (raw==6U && mask==6U) {
        if (center_credit<CENTER_CREDIT_MAX) ++center_credit;
    } else if (straight_active && !turn_side && straight_speed_limit()>FAST_PWM &&
               center_credit>=2U && now-straight_since>=70U &&
               (raw==2U || raw==4U || raw==6U) &&
               (mask==2U || mask==4U || mask==6U)) {
        center_credit-=2U;
        int error=mask==4U ? -10 : mask==2U ? 10 : 0;
        if (error) last_side=error<0 ? -1 : 1;
        tracked_error=error;
        center_drive(error,cruise_pwm);
        record_trace(raw,now,0);
        continue;
    } else {
        center_credit=0U;
        straight_active=0;
        cruise_pwm=STRAIGHT_PWM;
    }
    if(raw!=6 && mask==6) {
        reset_center_pd();
    }
    follow(raw,mask,now);
    record_trace(raw,now,0);
    if(raw!=6 && mask==6) straight_active=0;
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
