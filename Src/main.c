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

#include <string.h>
#include "race_timer.h"
#include "field_trial.h"
#include "fast_drive.h"
#include "finish_approach.h"
#include "course_trial.h"
#include "course_control.h"
#include "field35.h"
#include "telemetry37.h"
#include "upper_turn44.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */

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

enum { FINISH_ARM_AFTER_MS = 150U };
enum { EXIT53_OUTER_PWM = 200, EXIT53_NO_RACE_IR = UINT8_MAX };
typedef struct {
    int8_t reverse_side;
    bool damping;
} ExitYaw53;
static Settings33 selected_settings = {.mode=F33_BC399, .finish=FINISH_22};
static Settings33 run_settings;
static bool selected_exit53, run_exit53;
static ExitYaw53 exit53;
static UpperTurn44 upper_turn;
static Panel33 panel;
static RunDiag33 diag33;
static FastSteering steering;
static Steering32 steering32_state;
static CourseEvidence32 evidence32;
static AdaptiveState33 adaptive_state;
#ifdef OPTIMIZE33
static Adaptive33 adaptive_profile = ADAPTIVE33_PROFILE;
#else
static const Adaptive33 adaptive_profile = ADAPTIVE33_PROFILE;
#endif
#ifdef OPTIMIZE34
static CourseTuning34 encoder_profile34 = ENCODER34_PROFILE;
#else
static const CourseTuning34 encoder_profile34 = ENCODER34_PROFILE;
#endif
static Encoder34 wheel34;
static CourseEstimate34 estimator34;
static Calibration34 calibration34;
static volatile Bench34 encoder_service34;
static unsigned encoder_action34;
static int applied_left34, applied_right34;
static Local35 local35;
static RunDiag35 race_diag35;
static unsigned race_action35;
static DriveCommand before_encoder35;
#ifdef OPTIMIZE35
static Hybrid35 hybrid_profile35=HYBRID35_PROFILE;
#else
static const Hybrid35 hybrid_profile35=HYBRID35_PROFILE;
#endif
static FinishApproach stripe;
static Course course;
static unsigned course_action;
static MotorSide left_motor, right_motor;
static bool timer_was_running, finish_latched, finish_armed;
static uint32_t run_started_at;
static uint8_t applied_action37;
static struct {
    uint32_t chord_at, button_at, started, tick;
    uint8_t profile, state, buttons, stable;
    bool chord, released;
} meter37;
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

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */

static void turn_on_led(int color) {
    GPIOE->ODR = (GPIOE->ODR & ~0x1CU) | (uint32_t)color;
}

static void motor_pair(TIM_HandleTypeDef *timer, uint32_t forward, uint32_t reverse, int pwm) {
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    if (pwm < -PWM_MAX) pwm = -PWM_MAX;
    if (pwm >= 0) {
        __HAL_TIM_SET_COMPARE(timer, reverse, 0);
        __HAL_TIM_SET_COMPARE(timer, forward, pwm);
    } else {
        __HAL_TIM_SET_COMPARE(timer, forward, 0);
        __HAL_TIM_SET_COMPARE(timer, reverse, -pwm);
    }
}

static Mode33 base_mode34(void) {
    if (hybrid_mode35(run_settings.mode)) return F34_ABC;
    return run_settings.mode==F34_ENC ? (Mode33)encoder_profile34.base : run_settings.mode;
}

static const Adaptive33 *adaptive_mode34(Mode33 mode) {
    switch (mode) {
    case F33_ADAPTIVE: return &adaptive_profile;
    case F34_AC: return &factor_ac34;
    case F34_ABC: return &factor_abc34;
    default: return NULL;
    }
}

static void counters34(uint16_t counts[4]) {
    counts[0]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    counts[1]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    counts[2]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    counts[3]=(uint16_t)__HAL_TIM_GET_COUNTER(&htim5);
}

static void damp_exit53(uint8_t raw, bool centered_max, int *left, int *right) {
    if (raw == EXIT53_NO_RACE_IR || upper_turn.active) {
        exit53 = (ExitYaw53){0};
        return;
    }

    if (*left < 0 || *right < 0) {
        int8_t side = *left < 0 ? -1 : 1;
        Reading32 ir = reading32(raw);
        bool strong = ir.kind == EDGE32 || ir.kind == PAIR32 || ir.kind == WIDE32;
        if (strong && ir.side == side)
            exit53.reverse_side = side;
        else if (exit53.damping || exit53.reverse_side != side)
            exit53.reverse_side = 0;
        exit53.damping = false;
        return;
    }

    if (!exit53.reverse_side) return;
    bool inner_left = exit53.reverse_side < 0;
    int inner = inner_left ? *left : *right;
    int *outer = inner_left ? right : left;
    const MotorSide *motor = inner_left ? &left_motor : &right_motor;
    bool zero_after_reverse = motor->last_sign < 0 && inner == 0;

    /* With an original +399 request, this zero came from protected_pwm().
     * Its existing 10ms off window bounds damping without a second timer. */
    if (centered_max && zero_after_reverse && *outer == PWM_MAX) {
        *outer = EXIT53_OUTER_PWM;
        exit53.damping = true;
    } else if (exit53.damping || !zero_after_reverse) {
        exit53 = (ExitYaw53){0};
    }
}

static void drive(int left, int right, uint8_t raw) {
    bool centered_max = run_exit53 && raw == 6U && left == PWM_MAX && right == PWM_MAX;
    uint32_t left_now = HAL_GetTick();
    left = protected_pwm(&left_motor, left, left_now);
    uint32_t right_now = HAL_GetTick();
    right = protected_pwm(&right_motor, right, right_now);
    unsigned diagnostic=race_action35;
    if ((diagnostic&R35_ENCODER) &&
        protected_pwm(&left_motor,before_encoder35.left,left_now)==left &&
        protected_pwm(&right_motor,before_encoder35.right,right_now)==right) {
        diagnostic&=~R35_ENCODER;
        if (!(diagnostic&R35_LOCAL)) diagnostic&=~(R35_BRAKE|R35_UPPER);
    }

    if (run_exit53) damp_exit53(raw, centered_max, &left, &right);

    motor_pair(&htim8, TIM_CHANNEL_2, TIM_CHANNEL_1, left);
    motor_pair(&htim8, TIM_CHANNEL_4, TIM_CHANNEL_3, left);
    motor_pair(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, right);
    motor_pair(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4, right);
    motor_observe(&left_motor, left, left_now);
    motor_observe(&right_motor, right, right_now);
    if (timer_was_running) {
        Mode33 mode=base_mode34();
        const Adaptive33 *adaptive=adaptive_mode34(mode);
        int cap=hybrid_mode35(run_settings.mode)?hybrid_profile35.pace.high:
                adaptive ? adaptive->high : base33[mode].cap;
        diag_pwm33(&diag33, right_now, left, right, cap);
        diag_drive35(&race_diag35,right_now,diagnostic);
    }
    applied_left34=left;
    applied_right34=right;
    applied_action37=(uint8_t)diagnostic;
}

static void motor_stop(void) { drive(0, 0, EXIT53_NO_RACE_IR); }

/* Bit order X2, X1, X3, X4. The GPIO inputs read LOW on black. */
static uint8_t raw_sensors(void) {
    uint32_t f = GPIOF->IDR, g = GPIOG->IDR;
    return ((f & GPIO_PIN_14) ? 0U : 8U) |
           ((f & GPIO_PIN_13) ? 0U : 4U) |
           ((f & GPIO_PIN_15) ? 0U : 2U) |
           ((g & GPIO_PIN_0) ? 0U : 1U);
}

#if defined(STM32F103xE)
// Startup zeroes .bss only. The pair detects uninitialized SRAM.
static volatile uint32_t reboot37[2] __attribute__((section(".noinit"), used));

static void telemetry_boot37(void) {
    uint32_t id[3]={HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
    uint32_t reset=RCC->CSR & 0xFE000000U;
    uint32_t boot=reboot37[0];
    if ((boot ^ reboot37[1]) != 0x8AB76C35U || ++boot == 0) boot=1;
    reboot37[0]=boot;
    reboot37[1]=boot ^ 0x8AB76C35U;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    tl37_init(id,boot,reset);
}

static void telemetry_uart37(uint32_t now) {
    // USART error flags clear by reading SR, then DR. No HAL receive state,
    // interrupts, DMA, waits or pin changes are needed for USB reconnection.
    uint32_t status=USART1->SR;
    if (status & (USART_SR_RXNE|USART_SR_PE|USART_SR_FE|USART_SR_NE|USART_SR_ORE)) {
        uint8_t byte=(uint8_t)USART1->DR;
        if (status & 15U) tl37_fault(status & 15U);
        else tl37_rx((char)byte,now);
    }
    if ((status & USART_SR_TXE) && tl37_tx_ready()) USART1->DR=(uint8_t)tl37_tx();
}
#else
static void telemetry_boot37(void) {
    const uint32_t id[3]={0};
    tl37_init(id,1,0);
}
static void telemetry_uart37(uint32_t now) { (void)now; }
#endif

static void telemetry_row37(uint32_t now, uint8_t raw, int left, int right, uint8_t stage,
                            uint8_t flags, uint8_t stop) {
#if defined(STM32F103xE)
    uint32_t began=DWT->CYCCNT;
#endif
    if (applied_action37 & R35_ENCODER) flags |= TL37_ENCODER;
    if (stop || tl37_due(now,stage,applied_action37,flags)) {
        Trace37 row={
            .req_left=(int16_t)left, .req_right=(int16_t)right,
            .applied_left=(int16_t)applied_left34, .applied_right=(int16_t)applied_right34,
            .ir=raw, .stage=stage, .action=applied_action37, .flags=flags
        };
        counters34(row.counts);
        tl37_record(now,row,stop);
    }
#if defined(STM32F103xE)
    tl37_cost(DWT->CYCCNT - began);
#endif
}

// Bench starts only after a local chord and a separate KEY3 press/release.
// Local controls and the existing RaceTimer start always outrank telemetry.
enum { M37_MENU = 1, M37_TEST, M37_PRE = 250, M37_COAST = 750 };

static bool meter_service37(uint32_t now) {
    static const struct { int16_t left, right; uint16_t duration; } plans[]={
        {200,200,1250}, {300,300,1250}, {399,399,1250}, {200,300,650}, {300,200,650}
    };
    unsigned keys=0;
    if (HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_4)==GPIO_PIN_RESET) keys|=1U;
    if (HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_5)==GPIO_PIN_RESET) keys|=2U;
#if defined(STM32F103xE)
    if (HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_3)==GPIO_PIN_RESET) keys|=4U;
#endif
    if (!meter37.state) {
        if (keys!=3U || encoder_service34.active) {
            meter37.chord=false;
            return false;
        }
        if (!meter37.chord) {
            meter37.chord=true;
            meter37.chord_at=now;
        }
        if (now-meter37.chord_at>=1500U) {
            meter37.state=M37_MENU;
            meter37.stable=meter37.buttons=3;
            meter37.button_at=now;
            meter37.released=false;
            meter37.profile=0;
        }
        return meter37.state!=0;
    }
    unsigned idx=meter37.profile;
    if (meter37.state==M37_TEST) {
        uint32_t elapsed=now-meter37.started;
        unsigned end=M37_PRE+plans[idx].duration;
        if (keys || elapsed>=end+M37_COAST) {
            motor_stop();
            telemetry_row37(now,raw_sensors(),0,0,0,0,keys ? TL37_METER_ABORT : TL37_METER_DONE);
            meter37.state=M37_MENU;
            meter37.released=false;
            meter37.buttons=meter37.stable=(uint8_t)keys;
            meter37.button_at=now;
        } else if (meter37.tick!=now) {
            meter37.tick=now;
            bool powered=elapsed>=M37_PRE && elapsed<end;
            int left=powered ? plans[idx].left : 0;
            int right=powered ? plans[idx].right : 0;
            drive(left,right,EXIT53_NO_RACE_IR);
            turn_on_led(powered ? LED_WHITE : elapsed<M37_PRE ? LED_YELLOW : LED_CYAN);
            telemetry_row37(now,raw_sensors(),left,right,powered ? 2 : elapsed<M37_PRE ? 1 : 3,
                            powered ? TL37_DRIVING : 0,0);
        }
        return true;
    }

    if (keys!=meter37.buttons) {
        meter37.buttons=(uint8_t)keys;
        meter37.button_at=now;
    }
    if (now-meter37.button_at>=35U && (keys!=meter37.stable || (!keys && !meter37.released))) {
        unsigned previous=meter37.stable;
        meter37.stable=(uint8_t)keys;
        if (meter37.released && (keys==3U || keys&4U)) {
            memset(&meter37,0,sizeof(meter37));
            lock33(&panel,now);
        } else if (!keys) {
            if (meter37.released && previous==1U) meter37.profile=(uint8_t)((idx+1U)%5U);
            if (meter37.released && previous==2U) {
                meter37.state=M37_TEST;
                meter37.started=meter37.tick=now;
                tl37_begin(now,(uint8_t)(128U+idx));
                telemetry_row37(now,raw_sensors(),0,0,1,TL37_START,0);
            }
            meter37.released=true;
        }
    }
    motor_stop();
    if (meter37.state==M37_MENU) {
        unsigned pulse=now%1600U;
        turn_on_led(pulse/180U<=meter37.profile && pulse%180U<85U ? LED_PURPLE : 0);
    }
    return true;
}

static void update_panel(uint32_t now) {
    uint8_t buttons = 0;
    if (HAL_GPIO_ReadPin(GPIOG, GPIO_PIN_4) == GPIO_PIN_RESET) buttons |= TRIAL_KEY2;
    if (HAL_GPIO_ReadPin(GPIOG, GPIO_PIN_5) == GPIO_PIN_RESET) buttons |= TRIAL_KEY3;
    unsigned action=keys_pages33(&panel, buttons, now, 5U);
    unsigned page_before=(panel.page+4U)%5U;
    if (encoder_service34.active) {
        uint16_t counts[4];
        counters34(counts);
        bench_read34(&encoder_service34,counts,now);
        if (action==D34_CALIBRATE) bench_finish34(&encoder_service34,&calibration34,now);
        if (action==D33_NEXT_PAGE) { panel.page=(uint8_t)page_before; bench_reset34(&encoder_service34,counts,now); }
        if (action==D33_NEXT_FINISH) encoder_service34.active=false;
    } else if (action==D34_CALIBRATE && encoder_mode35(selected_settings.mode)) {
        uint16_t counts[4];
        counters34(counts);
        bench_reset34(&encoder_service34,counts,now);
    } else if (action==D33_NEXT_MODE) {
        selected_exit53 = !selected_exit53;
        encoder_service34.feedback=false;
    } else if (action==D33_NEXT_FINISH) {
        selected_settings.finish=(CourseFinish)((selected_settings.finish+1)%COURSE_FINISH_COUNT);
    }
    Bench34 display=encoder_service34;
    if (panel.page == 0) {
        uint32_t t = (now - panel.epoch) % 4200U;
        int color = led33(&panel, &diag33, now, LED_CYAN, selected_settings.finish);
        if (selected_exit53 && t >= 1650U) color = pulse33(t - 1650U, 1U, LED_WHITE);
        turn_on_led(color);
        return;
    }
    turn_on_led(race_led35(&panel,&diag33,&race_diag35,&display,calibrated34(&calibration34),now,
                           selected_settings.mode,selected_settings.finish));
}

static void start_run(uint32_t now) {
    timer_was_running = true;
    run_started_at = now;
    run_settings = selected_settings;
    run_exit53 = selected_exit53;
    exit53 = (ExitYaw53){0};
    upper_turn = (UpperTurn44){0};
    lock33(&panel, now);
    diag_start33(&diag33, now);
    steering = (FastSteering){0};
    steering32_state=(Steering32){0};
    evidence32=(CourseEvidence32){0};
    adaptive_state=(AdaptiveState33){0};
    stripe = (FinishApproach){0};
    finish_armed = false;
    course_begin(&course, now);
    encoder_service34.active=false;
    encoder_service34.feedback=false;
    encoder_action34=0;
    local35=(Local35){0};
    race_diag35=(RunDiag35){.sampled_at=now};
    race_action35=0;
    if (encoder_mode35(run_settings.mode)) {
        uint16_t counts[4];
        counters34(counts);
        encoder_reset34(&wheel34,counts,now);
        course_reset34(&estimator34,now);
    }
}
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
  lock33(&panel, last_control);
  telemetry_boot37();
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */

    bool timer_running = RaceTimer_IsRunning();
    uint32_t now = HAL_GetTick();
    if (!timer_running) {
        if (meter37.state==M37_TEST) {
            meter_service37(now);
            continue;
        }
        course_action = 0;
        encoder_action34 = 0;
        race_action35 = 0;
        motor_stop();
        if (timer_was_running) {
            lock33(&panel, now);
            if (!finish_latched) telemetry_row37(now,raw_sensors(),0,0,local35.stage,0,TL37_TIMER_STOP);
        }
        timer_was_running = false;
        finish_latched = false;
        if (!meter_service37(now)) update_panel(now);
        if (meter37.state!=M37_TEST) telemetry_uart37(now);
        continue;
    }
    if (finish_latched) {
        motor_stop();
        continue;
    }

    bool starting = !timer_was_running;
    if (starting) {
        if (meter37.state) motor_stop();
        memset(&meter37,0,sizeof(meter37));
        start_run(now);
        tl37_begin(now,(uint8_t)run_settings.mode);
        last_sprint_mask = UINT8_MAX;
        last_control = now - 1U;
    }

    uint8_t raw = raw_sensors();
    if (!finish_armed && now - run_started_at >= FINISH_ARM_AFTER_MS && raw != 15U)
        finish_armed = true;

    bool new_sample = raw != last_sprint_mask || now != last_control;
    Mode33 steering_mode=base_mode34();
    const Adaptive33 *adaptive=adaptive_mode34(steering_mode);
    const Tuning32 *tuning=&base33[adaptive ? F33_ADAPTIVE : steering_mode];
    if (new_sample) {
        CoursePhase before = course.phase;
        observe32(&course, &evidence32, tuning, raw, now);
        update_turn44(&upper_turn, before, &course, raw, now);
    }
    if (run_settings.finish != FINISH_22 && !new_sample) continue;
    bool at_stripe = run_settings.finish == FINISH_22 ? raw == 15U : finish_approach(&stripe, raw, now);
    if (run_settings.finish == FINISH_COURSE && !course_finish_allowed(&course)) at_stripe = false;
    if (finish_armed && at_stripe && !upper_turn.blocked_stripe) {
        course_action = 0;
        race_action35 = 0;
        finish_latched = true;
        diag33.finish_called=true;
        RaceTimer_Finish();
        motor_stop();
        telemetry_row37(now,raw,0,0,local35.stage,TL37_FINISH_CALL,TL37_FINISH);
        continue;
    }

    if (new_sample) {
        last_sprint_mask = raw;
        last_control = now;
        race_action35=0;
        DriveCommand command;
        if (hybrid_mode35(run_settings.mode))
            command=hybrid35(&local35,&adaptive_state,&hybrid_profile35,raw,now,&race_action35);
        else
            command=adaptive ? adaptive33(&adaptive_state,adaptive,raw,now)
                             : steer32(&steering32_state,&steering,tuning,raw,now);
        course_action=0;
        if (upper_turn.active) {
            command=steer_turn44(command,raw);
            course_action=HINT_RIGHT;
        }
        if (run_settings.mode==F33_MAP_U) {
            const CourseSettings settings={.mode=BOTH_U,.profile=1};
            command=course_steering(&course, &settings, command, raw, now, &course_action);
        }
        if (encoder_mode35(run_settings.mode)) {
            uint16_t counts[4];
            counters34(counts);
            encoder_read34(&wheel34,&calibration34,counts,now,applied_left34,applied_right34);
        }
        if (run_settings.mode==F34_ENC) {
            course_read34(&estimator34,&encoder_profile34,&wheel34,calibrated34(&calibration34),raw,now);
            before_encoder35=command;
            command=course_drive34(&estimator34,&wheel34,&encoder_profile34,command,raw,now,&encoder_action34);
            if (differs35(command,before_encoder35)) race_action35|=R35_BRAKE|R35_ENCODER;
            if (encoder_action34&&(estimator34.phase==UPPER_ENTRY||estimator34.phase==UPPER_U)) race_action35|=R35_UPPER;
            unsigned fault=estimator34.lost==E34_KNOWN ? 0U : estimator34.lost==E34_IR_GAP ? 2U : 3U;
            diag_sensor33(&diag33,now,raw,estimator34.phase,fault,encoder_action34);
        } else {
            if (run_settings.mode==F35_U_ENC) {
                before_encoder35=command;
                command=local_encoder35(&local35,&hybrid_profile35,&wheel34,calibrated34(&calibration34),
                                        command,raw,now,&race_action35);
            }
            bool upper=(race_action35&(R35_LOCAL|R35_ENCODER)) && !course.fault &&
                       (course.phase==UPPER_ENTRY || course.phase==UPPER_U);
            if (upper) race_action35|=R35_UPPER;
            diag_sensor33(&diag33,now,raw,course.phase,course.fault,course_action);
        }
        drive(command.left, command.right, raw);
        telemetry_row37(now,raw,command.left,command.right,local35.stage,
                        (finish_armed ? TL37_ARMED : 0) | (starting ? TL37_START : 0),0);
        turn_on_led(!raw ? LED_RED : command.side ? LED_YELLOW : LED_GREEN);
    }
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
