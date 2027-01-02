#include "app_main.h"
#include "cmd_parser.h"
#include "ema.h"
#include "encoder.h"
#include "gpio_ext.h"
#include "motor.h"
#include "pid.h"
#include "profiler.h"
#include "telemetry.h"
#include "uart_rx.h"
#include "uart_tx.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   /* led_0 (green) */
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    /* led_1 (red) */

#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    /* btn 0: cycle target */
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    /* btn 1: limit switch */

/* Timing parameters */
#define CONTROL_PERIOD_MS  10U         /* 100 Hz */
#define SAFETY_PERIOD_MS   20U         /*  50 Hz */
#define BLINK_HALF_MS     250U         /*   2 Hz */
#define DEBOUNCE_MS        20U

/* Control & safety defaults */
#define DEFAULT_KP          0.018f
#define DEFAULT_KI          0.030f
#define DEFAULT_KD          0.0055f
#define EFFORT_MIN         -1.0f
#define EFFORT_MAX          1.0f
#define TARGET_MIN_DEG    -60.0f
#define TARGET_MAX_DEG     60.0f
#define VEL_EMA_ALPHA       0.12f

static const float k_waypoints_deg[] = { 0.0f, 30.0f, 60.0f, -45.0f };
#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef  s_htim2  = { .Instance = TIM2 };
static TIM_HandleTypeDef  s_htim3  = { .Instance = TIM3 };
static UART_HandleTypeDef s_huart1 = { .Instance = USART1 };

static Motor_t            s_motor;
static Encoder_t          s_encoder;
static EMA_t              s_vel_ema;

static osThreadId_t       s_control_thread = NULL;
static osMessageQueueId_t s_cmd_queue      = NULL;

#define FLAG_SAFETY_TRIP  0x0001U

/* Shared telemetry snapshot written by ControlTask, read by SafetyTask */
typedef struct {
    float target;
    float angle;
    float effort;
    float p;
    float i;
    float d;
} TelemetrySnapshot_t;

static volatile TelemetrySnapshot_t s_telem = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
static volatile bool                s_fault_active = false;

typedef struct {
    bool     stable;
    bool     last_raw;
    uint32_t last_change_ms;
} Debounce_t;

static void Debounce_Init(Debounce_t* db, bool initial, uint32_t now_ms) {
    db->stable         = initial;
    db->last_raw       = initial;
    db->last_change_ms = now_ms;
}

static bool Debounce_Update(Debounce_t* db, bool raw, uint32_t now_ms) {
    bool prev_stable = db->stable;
    if (raw != db->last_raw) {
        db->last_raw       = raw;
        db->last_change_ms = now_ms;
    } else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }
    return (!prev_stable && db->stable);
}

static float clamp_target(float deg) {
    if (deg < TARGET_MIN_DEG) {
        return TARGET_MIN_DEG;
    }
    if (deg > TARGET_MAX_DEG) {
        return TARGET_MAX_DEG;
    }
    return deg;
}

static void UartRxTask(void* arg) {
    (void)arg;
    CmdLineBuffer_t lb;
    CmdLine_Init(&lb);
    uint8_t rx_buf[32];

    for (;;) {
        uint16_t n = UART_ReceiveBytes(&s_huart1, rx_buf, (uint16_t)sizeof(rx_buf), osWaitForever);
        for (uint16_t idx = 0U; idx < n; idx++) {
            Cmd_t cmd;
            if (CmdLine_FeedByte(&lb, rx_buf[idx], &cmd) && s_cmd_queue != NULL) {
                (void)osMessageQueuePut(s_cmd_queue, &cmd, 0U, 0U);
            }
        }
    }
}

static void ControlTask(void* arg) {
    (void)arg;
    PID_Config_t pid_cfg = {
        .kp      = DEFAULT_KP,
        .ki      = DEFAULT_KI,
        .kd      = DEFAULT_KD,
        .out_min = EFFORT_MIN,
        .out_max = EFFORT_MAX
    };
    PID_State_t pid_state;
    (void)PID_Init(&pid_cfg, &pid_state);

    float      goal_deg  = 0.0f;
    float      rate_dps  = 0.0f;   /* 0 = raw step mode; > 0 = profiled slew mode */
    uint8_t    step      = 0U;
    Profiler_t prof;
    Profiler_Init(&prof, 0.0f, 60.0f);

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    Debounce_t cycle_btn;
    Debounce_Init(&cycle_btn, false, next_tick);

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float    dt  = (float)(now - last_tick) / 1000.0f;
        last_tick    = now;

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        /* Drain live tuning commands from UartRxTask */
        Cmd_t cmd;
        while (s_cmd_queue != NULL &&
               osMessageQueueGet(s_cmd_queue, &cmd, NULL, 0U) == osOK) {
            switch (cmd.type) {
                case CMD_SET_KP:
                    if (cmd.value >= 0.0f) {
                        pid_cfg.kp = cmd.value;
                    }
                    break;
                case CMD_SET_KI:
                    if (cmd.value >= 0.0f) {
                        pid_cfg.ki = cmd.value;
                        if (cmd.value == 0.0f) {
                            pid_state.integral = 0.0f;
                        }
                    }
                    break;
                case CMD_SET_KD:
                    if (cmd.value >= 0.0f) {
                        pid_cfg.kd = cmd.value;
                    }
                    break;
                case CMD_SET_TARGET:
                    goal_deg = clamp_target(cmd.value);
                    Profiler_SetTarget(&prof, goal_deg);
                    break;
                case CMD_SET_RATE:
                    if (cmd.value >= 0.0f) {
                        rate_dps = cmd.value;
                        if (rate_dps > 0.0f) {
                            Profiler_Init(&prof, s_encoder.angle_deg, rate_dps);
                            Profiler_SetTarget(&prof, goal_deg);
                        }
                    }
                    break;
                default:
                    break;
            }
        }

        /* Optional button 0 waypoint cycle */
        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
            step     = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            goal_deg = k_waypoints_deg[step];
            Profiler_SetTarget(&prof, goal_deg);
        }

        /* Safety trip check */
        uint32_t flags = osThreadFlagsWait(FLAG_SAFETY_TRIP, osFlagsWaitAny, 0U);
        if (((flags & osFlagsError) == 0U) && ((flags & FLAG_SAFETY_TRIP) != 0U)) {
            PID_Reset(&pid_state);
            Motor_SetEffort(&s_motor, 0.0f);
        }

        if (dt > 0.0f && Encoder_Update(&s_encoder, dt)) {
            float angle_deg     = s_encoder.angle_deg;
            float raw_vel_deg_s = s_encoder.omega_deg_s;
            float ema_vel_deg_s = EMA_Update(&s_vel_ema, raw_vel_deg_s);

            float active_target = (rate_dps > 0.0f) ? Profiler_Update(&prof, dt) : goal_deg;

            if (s_fault_active) {
                PID_Reset(&pid_state);
                Motor_SetEffort(&s_motor, 0.0f);
                s_telem.target = active_target;
                s_telem.angle  = angle_deg;
                s_telem.effort = 0.0f;
                s_telem.p      = 0.0f;
                s_telem.i      = 0.0f;
                s_telem.d      = 0.0f;
            } else {
                /* Compute PID with kd=0 inside PID_Update and apply EMA-smoothed D term */
                PID_Config_t pi_cfg = pid_cfg;
                pi_cfg.kd           = 0.0f;
                (void)PID_Update(&pi_cfg, &pid_state, active_target, angle_deg, dt);

                float p_term = pid_state.last_p;
                float i_term = pid_state.last_i;
                float d_term = -pid_cfg.kd * ema_vel_deg_s;
                float effort = p_term + i_term + d_term;
                if (effort > pid_cfg.out_max) {
                    effort = pid_cfg.out_max;
                } else if (effort < pid_cfg.out_min) {
                    effort = pid_cfg.out_min;
                }

                Motor_SetEffort(&s_motor, effort);

                s_telem.target = active_target;
                s_telem.angle  = angle_deg;
                s_telem.effort = effort;
                s_telem.p      = p_term;
                s_telem.i      = i_term;
                s_telem.d      = d_term;
            }
        }

        next_tick += CONTROL_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void* arg) {
    (void)arg;
    uint32_t   next_tick = osKernelGetTickCount();
    Debounce_t limit_btn;
    uint8_t    tx_buf[TELEMETRY_FRAME_SIZE(6)];
    Debounce_Init(&limit_btn, false, next_tick);

    for (;;) {
        uint32_t now       = osKernelGetTickCount();
        bool     raw_limit = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);
        (void)Debounce_Update(&limit_btn, raw_limit, now);

        if (limit_btn.stable) {
            s_fault_active = true;
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
            if (s_control_thread != NULL) {
                (void)osThreadFlagsSet(s_control_thread, FLAG_SAFETY_TRIP);
            }
        } else {
            s_fault_active = false;
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }

        const float vals[6] = {
            s_telem.target,
            s_telem.angle,
            s_telem.effort,
            s_telem.p,
            s_telem.i,
            s_telem.d
        };
        size_t frame_len = Telemetry_PackFrame(tx_buf, sizeof(tx_buf), now, vals, 6U);
        if (frame_len > 0U) {
            UART_SendBytes(&s_huart1, tx_buf, (uint16_t)frame_len);
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_control_attr = {
    .name       = "ControlTask",
    .stack_size = 1536U,

.priority   = osPriorityNormal,
};
static const osThreadAttr_t s_safety_attr = {
.name       = "SafetyTask",
.stack_size = 1024U,
.priority   = osPriorityAboveNormal,
};
static const osThreadAttr_t s_uart_rx_attr = {
.name       = "UartRxTask",
.stack_size = 1024U,
.priority   = osPriorityBelowNormal,
};
void App_Init(void) {
Motor_Init(&s_motor, &s_htim2, TIM_CHANNEL_1);
(void)Encoder_Init(&s_encoder, &s_htim3, ENCODER_DEFAULT_CPR);
(void)EMA_Init(&s_vel_ema, VEL_EMA_ALPHA);
GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
s_cmd_queue      = osMessageQueueNew(16U, sizeof(Cmd_t), NULL);
s_control_thread = osThreadNew(ControlTask, NULL, &s_control_attr);
(void)osThreadNew(SafetyTask, NULL, &s_safety_attr);
(void)osThreadNew(UartRxTask, NULL, &s_uart_rx_attr);
}