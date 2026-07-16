/*
 * ThreadX application entry: 3 tasks + safety watchdog timer.
 * Target: Renesas RZ/N1 (also builds against the ThreadX host port for SIL).
 */
#include "tx_api.h"
#include "pid.h"
#include "encoder.h"
#include "ethercat_parser.h"
#include "safety_watchdog.h"

#define STACK_SIZE 4096

static TX_THREAD th_control, th_uros, th_telemetry;
static TX_TIMER  wd_timer;
static UCHAR stacks[3][STACK_SIZE];

static pid_t      speed_pid;
static encoder_t  enc[4];
static watchdog_t ros_wd;

/* Provided by BSP / hardware layer */
extern int32_t bsp_read_encoder(int idx);
extern void    bsp_set_motor_pwm(int idx, int16_t pwm);
extern void    bsp_motor_power(int enable);
extern int     ec_cycle_exchange(ec_pdo_out_t *out, ec_pdo_in_t *in);
extern uint32_t bsp_millis(void);
extern void    uros_spin_some(void);
extern float   uros_get_target_speed(void);
extern int     uros_heartbeat_pending(void);
extern void    telemetry_publish(void);

static void control_task(ULONG arg)
{
    (void)arg;
    ec_pdo_in_t  pdo_in;
    ec_pdo_out_t pdo_out = {0};
    const float dt = 0.001f; /* 1 kHz */

    while (1) {
        if (ec_cycle_exchange(&pdo_out, &pdo_in) == 0 && ec_slave_operational(&pdo_in)) {
            float v = 0.0f;
            for (int i = 0; i < 4; i++)
                v += encoder_update(&enc[i], pdo_in.wheel_count[i], dt);
            v *= 0.25f;

            const float target = uros_get_target_speed();
            const float u = pid_update(&speed_pid, target, v, dt);

            const int16_t pwm = wd_motors_enabled(&ros_wd) ? (int16_t)(u * 1000.0f) : 0;
            pdo_out.motor_pwm[0] = pwm;
            pdo_out.motor_pwm[1] = pwm;
        }
        tx_thread_sleep(1); /* tick = 1ms */
    }
}

static void uros_task(ULONG arg)
{
    (void)arg;
    while (1) {
        uros_spin_some();
        if (uros_heartbeat_pending())
            wd_kick(&ros_wd, bsp_millis());
        tx_thread_sleep(10); /* 100 Hz */
    }
}

static void telemetry_task(ULONG arg)
{
    (void)arg;
    while (1) {
        telemetry_publish();
        tx_thread_sleep(100); /* 10 Hz */
    }
}

static void wd_timer_cb(ULONG arg)
{
    (void)arg;
    if (wd_check(&ros_wd, bsp_millis()) == WD_TRIPPED)
        bsp_motor_power(0); /* hard cut */
}

void tx_application_define(void *first_unused)
{
    (void)first_unused;

    pid_init(&speed_pid, 0.8f, 2.5f, 0.01f, -1.0f, 1.0f, 0.5f);
    for (int i = 0; i < 4; i++) encoder_init(&enc[i], 4096, 0.032f, 0.3f);
    wd_init(&ros_wd, 200 /* ms */);

    tx_thread_create(&th_control,  "control",  control_task,  0, stacks[0], STACK_SIZE, 2,  2,  TX_NO_TIME_SLICE, TX_AUTO_START);
    tx_thread_create(&th_uros,     "uros",     uros_task,     0, stacks[1], STACK_SIZE, 8,  8,  TX_NO_TIME_SLICE, TX_AUTO_START);
    tx_thread_create(&th_telemetry,"telemetry",telemetry_task,0, stacks[2], STACK_SIZE, 20, 20, TX_NO_TIME_SLICE, TX_AUTO_START);
    tx_timer_create(&wd_timer, "ros_wd", wd_timer_cb, 0, 50, 50, TX_AUTO_ACTIVATE);
}
