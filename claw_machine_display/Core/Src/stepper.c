/*
 * stepper.c - X/Y gantry stepper driver for the magnet claw machine
 *
 * Uses the 4-step full-step sequence (two coils on at all times) for the
 * 28BYJ-48, which gives more torque than half-stepping. Each call to
 * Stepper_Tick() advances every moving axis by one full step.
 */
#include "stepper.h"
#include "main.h"   /* pin labels X_IN1_Pin, X_IN1_GPIO_Port, ... from CubeMX */

typedef struct {
    GPIO_TypeDef     *port[4];
    uint16_t          pin[4];
    volatile int32_t  position;   /* steps since power-up              */
    volatile int32_t  remaining;  /* steps left to move; sign = direction */
    uint8_t           phase;      /* 0..3, index into FULL_STEP        */
    uint16_t ticks_per_step;
    uint16_t tick_count;
} StepperAxis;

/* Coil pattern for IN1..IN4, one row per full step (two coils always on). */
static const uint8_t FULL_STEP[4][4] = {
    {1, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 1},
    {1, 0, 0, 1},
};

static const uint8_t COILS_OFF[4] = {0, 0, 0, 0};

static StepperAxis axes[2] = {
    [AXIS_X] = {
        .port = {X_IN1_GPIO_Port, X_IN2_GPIO_Port, X_IN3_GPIO_Port, X_IN4_GPIO_Port},
        .pin  = {X_IN1_Pin,       X_IN2_Pin,       X_IN3_Pin,       X_IN4_Pin},
        .ticks_per_step = x_ticks_per_step,
    },
    [AXIS_Y] = {
        .port = {Y_IN1_GPIO_Port, Y_IN2_GPIO_Port, Y_IN3_GPIO_Port, Y_IN4_GPIO_Port},
        .pin  = {Y_IN1_Pin,       Y_IN2_Pin,       Y_IN3_Pin,       Y_IN4_Pin},
        .ticks_per_step = y_ticks_per_step,
    },
};

static void write_coils(StepperAxis *a, const uint8_t coils[4])
{
    for (int i = 0; i < 4; i++) {
        HAL_GPIO_WritePin(a->port[i], a->pin[i],
                          coils[i] ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}


void Stepper_Init(void)
{
    write_coils(&axes[AXIS_X], COILS_OFF);
    write_coils(&axes[AXIS_Y], COILS_OFF);
}


void Stepper_MoveSteps(Axis axis, int32_t steps)
{
    /* Block the TIM2 interrupt for a moment so it can't change
     * 'remaining' while we are writing it. */
    __disable_irq();
    axes[axis].remaining = steps;
    __enable_irq();
}


void Stepper_MoveMM(Axis axis, float mm)
{
    Stepper_MoveSteps(axis, (int32_t)(mm * STEPS_PER_MM));
}


uint8_t Stepper_IsBusy(Axis axis)
{
    return axes[axis].remaining != 0;
}


int32_t Stepper_GetPosition(Axis axis)
{
    return axes[axis].position;
}


void Stepper_Tick(void)
{
    for (int i = 0; i < 2; i++) {
        StepperAxis *a = &axes[i];
        if (a->remaining == 0) {
            a->tick_count = 0;
            continue;
        }


        /* Only step this axis every ticks_per_step ticks (its own speed). */
        if (++a->tick_count < a->ticks_per_step) {
            continue;
        }
        a->tick_count = 0;


        int8_t dir = (a->remaining > 0) ? 1 : -1;
        a->phase = (uint8_t)((a->phase + dir) & 0x03);
        write_coils(a, FULL_STEP[a->phase]);


        a->remaining -= dir;
        a->position  += dir;


        /* Turn the coils off once the move is done so the motor
         * and the ULN2003 board don't heat up while sitting still. */
        if (a->remaining == 0) {
            write_coils(a, COILS_OFF);
        }
    }
}
