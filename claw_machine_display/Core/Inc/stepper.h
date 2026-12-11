/*
 * stepper.h - X/Y gantry stepper driver for the magnet claw machine
 *
 * Hardware: 2x 28BYJ-48 5V steppers, each on its own ULN2003 board.
 *   X axis: IN1-IN4 = PC0, PC1, PC4, PC3 (CubeMX labels X_IN1..X_IN4)
 *           Zio: CN9-3 (A1), CN9-7 (A3), CN9-9 (A4), CN9-5 (A2)
 *   Y axis: IN1-IN4 = PD3, PD4, PD5, PD6 (CubeMX labels Y_IN1..Y_IN4)
 *           Zio: CN9-10 (D55), CN9-8 (D54), CN9-6 (D53), CN9-4 (D52)
 *
 * Stepper_Tick() must be called every 2 ms from the TIM2 interrupt.
 * Each axis keeps its own target, so X and Y can move one at a time
 * or at the same time without affecting each other.
 */
#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>

typedef enum { AXIS_X = 0, AXIS_Y = 1 } Axis;

/* 28BYJ-48 in full-step mode: about 2048 steps per output shaft turn. */
#define STEPS_PER_REV   2048.0f

/* GT2 belt on a 20-tooth pulley moves 20 x 2 mm = 40 mm per turn.
 * If you use a string spool instead, set this to 3.1416 x spool diameter (mm). */
#define MM_PER_REV      40.0f

#define STEPS_PER_MM    (STEPS_PER_REV / MM_PER_REV)

#define x_ticks_per_step 6 //this is the servo belt
#define y_ticks_per_step 3 //this is the arm belt

void    Stepper_Init(void);                       /* all coils off */
void    Stepper_MoveSteps(Axis axis, int32_t steps); /* + or -, returns immediately */
void    Stepper_MoveMM(Axis axis, float mm);      /* + or -, returns immediately */
uint8_t Stepper_IsBusy(Axis axis);                /* 1 while the axis is still moving */
int32_t Stepper_GetPosition(Axis axis);           /* steps from power-up */
void    Stepper_Tick(void);                       /* call from TIM2 every 2 ms */

#endif /* STEPPER_H */
