#include "app_main.h"
#include "ema.h"
#include "encoder.h"
#include "gpio_ext.h"
#include "profiler.h"
#include "servo.h"
#include "telemetry.h"
#include "uart_tx.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   // led_0 (green)
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    // led_1 (red)

#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    // btn 0: cycle target
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    // btn 1: limit switch

/* Timing parameters */
#define MOTION_PERIOD_MS  10U          /* 100 Hz */
#define SAFETY_PERIOD_MS  20U          /*  50 Hz */
#define BLINK_HALF_MS    250U          /*   2 Hz */
#define DEBOUNCE_MS       20U

#define ARM_MAX_RATE_DPS       60.0f
#define ARM_SAFE_ANGLE          0.0f
#define VEL_EMA_ALPHA           0.20f
#define OVERSPEED_LIMIT_DPS   100.0f
#define OVERSPEED_HOLD_MS    1000U
#define STALE_CMD_VEL_DPS      15.0f
#define STALE_ENC_VEL_DPS       1.0f
#define STALE_TIMEOUT_MS      200U

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Shared hardware handles */
static TIM_HandleTypeDef  s_htim2   = { .Instance = TIM2 };
static TIM_HandleTypeDef  s_htim3   = { .Instance = TIM3 };
static UART_HandleTypeDef s_huart1  = { .Instance = USART1 };
static Servo_t            s_arm;
static Encoder_t          s_encoder;
static EMA_t              s_vel_ema;
static osThreadId_t       s_motion_thread = NULL;   /* set once in App_Init */
static volatile float     s_cmd_angle_deg = 0.0f;

#define FLAG_SAFETY_TRIP  0x0001U              /* SafetyTask -> MotionTask */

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

// Returns true on rising edge (unpressed -> pressed)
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

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    uint8_t    step       = 0U;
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

        bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
            step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            Profiler_SetTarget(&prof, k_waypoints_deg[step]);
        }

        /* Safety trip: retract through the profiler so its state stays truthful */
        uint32_t flags = osThreadFlagsWait(FLAG_SAFETY_TRIP, osFlagsWaitAny, 0U);
        if (((flags & osFlagsError) == 0U) && ((flags & FLAG_SAFETY_TRIP) != 0U)) {
            step = 0U;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
        }

        float cmd_deg   = Profiler_Update(&prof, dt);
        s_cmd_angle_deg = cmd_deg;
        Servo_SetAngle(&s_arm, cmd_deg);   /* MotionTask is the sole servo owner */

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void* arg) {
    (void)arg;

    uint32_t   next_tick         = osKernelGetTickCount();
    uint32_t   last_tick         = next_tick;
    uint32_t   overspeed_until   = 0U;
    uint32_t   stale_ms          = 0U;
    float      prev_cmd_deg      = 0.0f;
    bool       overspeed_latched = false;
    bool       stale_fault       = false;
    Debounce_t limit_btn;
    uint8_t    tx_buf[TELEMETRY_FRAME_SIZE(3)];

    Debounce_Init(&limit_btn, false, next_tick);

    for (;;) {
        uint32_t now   = osKernelGetTickCount();
        uint32_t dt_ms = now - last_tick;
        float    dt_s  = (float)dt_ms / 1000.0f;
        last_tick      = now;

        if (dt_s > 0.0f && Encoder_Update(&s_encoder, dt_s)) {
            float angle_deg     = s_encoder.angle_deg;
            float raw_vel_deg_s = s_encoder.omega_deg_s;
            (void)EMA_Update(&s_vel_ema, raw_vel_deg_s);
            float ema_vel_deg_s = s_vel_ema.value_deg_s;

            float cmd_deg       = s_cmd_angle_deg;
            float cmd_vel_deg_s = (cmd_deg - prev_cmd_deg) / dt_s;
            prev_cmd_deg        = cmd_deg;

            if (fabsf(ema_vel_deg_s) > OVERSPEED_LIMIT_DPS) {
                overspeed_until   = now + OVERSPEED_HOLD_MS;
                overspeed_latched = true;
            } else if (overspeed_latched && ((int32_t)(now - overspeed_until) >= 0)) {
                overspeed_latched = false;
            }

            /* Frozen-encoder check: profiler is slewing while encoder reports ~0 deg/s */
            if ((fabsf(cmd_vel_deg_s) > STALE_CMD_VEL_DPS) &&
                (fabsf(raw_vel_deg_s) < STALE_ENC_VEL_DPS)) {
                stale_ms += dt_ms;
                if (stale_ms >= STALE_TIMEOUT_MS) {
                    stale_fault = true;
                }
            } else {
                stale_ms = 0U;
                if (fabsf(raw_vel_deg_s) >= STALE_ENC_VEL_DPS) {
                    stale_fault = false;
                }
            }

            const float telemetry_vals[3] = { angle_deg, raw_vel_deg_s, ema_vel_deg_s };
            size_t frame_len = Telemetry_PackFrame(tx_buf, sizeof(tx_buf), now, telemetry_vals, 3U);
            if (frame_len > 0U) {
                UART_SendBytes(&s_huart1, tx_buf, (uint16_t)frame_len);
            }
        }

        bool raw_limit = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);
        (void)Debounce_Update(&limit_btn, raw_limit, now);

        if (limit_btn.stable || overspeed_latched || stale_fault) {
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
            (void)osThreadFlagsSet(s_motion_thread, FLAG_SAFETY_TRIP);
        } else {
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_motion_attr = {
    .name       = "MotionTask",
    .stack_size = 1024U,
    .priority   = osPriorityNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name       = "SafetyTask",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityAboveNormal),
};

void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);
    (void)Encoder_Init(&s_encoder, &s_htim3, ENCODER_DEFAULT_CPR);
    (void)EMA_Init(&s_vel_ema, VEL_EMA_ALPHA);

    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    s_motion_thread = osThreadNew(MotionTask, NULL, &s_motion_attr);
    (void)osThreadNew(SafetyTask, NULL, &s_safety_attr);
}
