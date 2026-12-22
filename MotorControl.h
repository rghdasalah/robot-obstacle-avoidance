/* =======================================================================
 * MotorControl.h
 *
 * Pin / timing definitions and tiny inline helpers for the
 * TM4C123GH6PM + L298N drive stage described in MotorControl.c
 *
 * Wiring recap
 *   PB6  ? ENA   (right-wheel enable / speed)
 *   PB7  ? ENB   (left-wheel  enable / speed)
 *   PF2  ? IN1   (right BACK)
 *   PF3  ? IN2   (right FORWARD)
 *   PC4  ? IN3   (left  BACK)
 *   PC5  ? IN4   (left  FORWARD)
 * =====================================================================*/
#ifndef MOTORCONTROL_H_
#define MOTORCONTROL_H_

#include <stdint.h>
#include "TM4C123GH6PM.h"       /* peripheral-register header */


/* ------------------- wheel selector ---------------------------------- */
#define RIGHT   0
#define LEFT    1

/* ------------------- GPIO bit-masks ---------------------------------- */
#define IN1     (1U << 2)       /* PF2 */
#define IN2     (1U << 3)       /* PF3 */
#define IN3     (1U << 4)       /* PC4 */
#define IN4     (1U << 5)       /* PC5 */
#define ENA     (1U << 6)       /* PB6 */
#define ENB     (1U << 7)       /* PB7 */

/* ------------------- crude delay constants --------------------------- */
#define T_FORWARD    4000U
#define T_STOP       1000U
#define T_BACKWARD   4000U

/* ---------------------------------------------------------------------
 * millisecond busy-wait (same loop constant as in MotorControl.c)
 * -------------------------------------------------------------------*/
static inline void Delay_ms(uint32_t ms)
{
    while (ms--)
        for (uint32_t i = 0; i < 3180U; ++i)
            __NOP();
}

/* ---------------------------------------------------------------------
 * Inline direction helpers (PORT-F = right wheel, PORT-C = left wheel)
 * -------------------------------------------------------------------*/
static inline void WheelForward(uint8_t wheel)
{
    if (wheel == RIGHT) {               /* IN2 = 1 , IN1 = 0 */
        GPIOF->DATA |=  IN2;
        GPIOF->DATA &= ~IN1;
    } else {                            /* IN4 = 1 , IN3 = 0 */
        GPIOC->DATA |=  IN4;
        GPIOC->DATA &= ~IN3;
    }
}


static inline void WheelBackward(uint8_t wheel)
{
    if (wheel == RIGHT) {               /* IN1 = 1 , IN2 = 0 */
        GPIOF->DATA |=  IN1;
        GPIOF->DATA &= ~IN2;
    } else {                            /* IN3 = 1 , IN4 = 0 */
        GPIOC->DATA |=  IN3;
        GPIOC->DATA &= ~IN4;
    }
}

static inline void WheelBrake(uint8_t wheel)      /* fast electrical brake */
{
    if (wheel == RIGHT)
        GPIOF->DATA |= (IN1 | IN2);
    else
        GPIOC->DATA |= (IN3 | IN4);
}

static inline void WheelCoast(uint8_t wheel)      /* free-wheel / no drive */
{
    if (wheel == RIGHT)
        GPIOF->DATA &= ~(IN1 | IN2);
    else
        GPIOC->DATA &= ~(IN3 | IN4);
}

static inline void CW_Rotation()
{
	
			// Right wheel to move backward
        GPIOF->DATA &= ~IN2;
        GPIOF->DATA |= IN1;
	
			// Left wheel to move forward
        GPIOC->DATA |=  IN4;
        GPIOC->DATA &= ~IN3;
					
	
				Delay_ms(100);
	
				WheelBrake(RIGHT);
				WheelBrake(LEFT);

    
}

/* ---------------------------------------------------------------------
 * Prototypes for the initialisation routines implemented in
 * MotorControl.c
 * -------------------------------------------------------------------*/


#endif /* MOTORCONTROL_H_ */
