/****************************************************************************
 * HC-SR04 driver · TM4C123GH6PM · 16 MHz crystal / 9 600 Bd UART0 console
 * Trigger  : PB0  (output)
 * Echo     : PB1  (input)
 * UART0 TX : PA1  ? ICDI USB-to-UART ? PuTTY/Tera Term
 * UART0 RX : PA0  (not used, but enabled so UART block can run)
 ****************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include "MotorControl.h"
#include "ann.h"



#include "project.h"                 // (pin aliases, prototypes, etc.)
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/timer.h"
#include "driverlib/uart.h"
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#define GPIO_PA0_U0RX          0x00000001
#define GPIO_PA1_U0TX          0x00000401
/* ------------------------------------------------------------------------
 *  UART helper
 * ----------------------------------------------------------------------*/
static void UART0_Init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);

    /* map PA0 / PA1 to UART0 */
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    UARTConfigSetExpClk(UART0_BASE,
                        SysCtlClockGet(),
                        9600,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                        UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);
}
static void UART0_PutStr(const char *s)
{
    while (*s) UARTCharPut(UART0_BASE, *s++);
}

/* ------------------------------------------------------------------------
 *  HC-SR04 initialisation  (unchanged except for comments)
 * ----------------------------------------------------------------------*/
void HCSR04_Init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER2);

    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_0);   /* TRIG */
    GPIOPinTypeGPIOInput (GPIO_PORTB_BASE, GPIO_PIN_1);   /* ECHO right*/
	  GPIOPinTypeGPIOInput (GPIO_PORTB_BASE, GPIO_PIN_2);   /* ECHO mid*/
    GPIOPinTypeGPIOInput (GPIO_PORTB_BASE, GPIO_PIN_3);   /* ECHO left*/


    /* Timer2B set up for edge-time capture (not used further here)       */
    TimerConfigure    (TIMER2_BASE,
                       TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_CAP_TIME);
    TimerControlEvent (TIMER2_BASE, TIMER_B, TIMER_EVENT_BOTH_EDGES);
    TimerEnable       (TIMER2_BASE, TIMER_B);
}

/* ------------------------------------------------------------------------
 *  One distance reading in centimetres
 *  (identical logic; just calculates and returns)
 * ----------------------------------------------------------------------*/
float HCSR04_ReadCM(echo_pin)
{
    uint32_t count = 0;
		int32_t  timeout;
	
	  

    /* Send 10 µs TRIG pulse */
	
	//reset pulse trigger
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0, 0);
    SysCtlDelay(2);
	
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0, GPIO_PIN_0);
    SysCtlDelay(160);                            /* ˜10 µs at 16 MHz /3 */
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_0, 0);

    /* Wait for rising edge on ECHO (=30 ms) */
    timeout = 30000;
    while ((GPIOPinRead(GPIO_PORTB_BASE, echo_pin) == 0) && timeout--) ;
    if (timeout <= 0) return -1.0f;              /* no echo */

    /* Measure HIGH time (=30 ms) */
    timeout = 30000;
    while ((GPIOPinRead(GPIO_PORTB_BASE, echo_pin) != 0) && timeout--) {
        ++count;
        SysCtlDelay(1);                          /* ˜0.19 µs per loop */
    }
    if (timeout <= 0) return -1.0f;              /* out of range */

    /* µs ? cm  (58 µs ˜ 1 cm round-trip) */
    return (float)count / 58.0f;
}

static void DirPins_Init(void)
{
    /* enable clocks: Port-F (bit 5) and Port-C (bit 2) */
    SYSCTL->RCGCGPIO |= (1U<<5) | (1U<<2);

    /* --- right wheel: PF2 / PF3 ----------------------*/
    GPIOF->DIR   |= IN1 | IN2;
    GPIOF->DEN   |= IN1 | IN2;
    GPIOF->AFSEL &= ~(IN1 | IN2);   /* ensure GPIO */

    /* --- left wheel: PC4 / PC5 -----------------------*/
    GPIOC->DIR   |= IN3 | IN4;
    GPIOC->DEN   |= IN3 | IN4;
    GPIOC->AFSEL &= ~(IN3 | IN4);
}

/* enable lines on PB6 / PB7 held HIGH (no PWM here) */
static void EnablePins_Init(void)
{
    SYSCTL->RCGCGPIO |= (1U<<1);        /* Port-B clk */

    GPIOB->DIR |= ENA | ENB;
    GPIOB->DEN |= ENA | ENB;
    GPIOB->DATA |= ENA | ENB;           /* full-speed enable */
}



/* ------------------------------------------------------------------------
 *  main – prints one reading per second
 * ----------------------------------------------------------------------*/


/* ------------- shared payloads ---------------------------------- */
typedef struct { float dR, dM, dL; } dist_t;
static volatile dist_t g_dist;            /* set by Read, used by Predict */

typedef enum { CMD_FWD = 0, CMD_TURN } cmd_t;
static volatile cmd_t  g_cmd;        /* set by Predict, used by Drive */

/* ------------- task handles ------------------------------------- */
static TaskHandle_t hRead, hPredict, hDrive;



/* ======================  TASK 1 – read  ========================= */
static void vReadTask(void *arg)
{
    const TickType_t T_200ms = pdMS_TO_TICKS(200);
	
    TickType_t wake = xTaskGetTickCount();

    for (;;)
    {
        g_dist.dR = HCSR04_ReadCM(GPIO_PIN_1); // Only use the right sensor now
        Delay_ms(100);

        // Remove other sensors (middle and left)
        g_dist.dM = g_dist.dL = 0.0f; // Set left and middle distances to 0 (or any value to indicate no sensor)

        /* kick the Predictor */
        xTaskNotifyGive(hPredict);

        vTaskDelayUntil(&wake, T_200ms);
    }
}


/* ======================  TASK 2 – predict  ====================== */
static void vPredictTask(void *arg)
{
    for (;;)
    {
        /* wait until ReadTask gives us a token */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        // Here, use the right sensor reading to decide if the robot should move forward or turn.
        // If distance is larger than a threshold (e.g., 20 cm), move forward, else turn
        if (g_dist.dR > 20.0f) {
            g_cmd = CMD_FWD;  // Move forward
        } else {
            g_cmd = CMD_TURN; // Turn if the distance is too short
        }

        /* kick the Driver */
        xTaskNotifyGive(hDrive);
    }
}



/* ======================  TASK 3 – drive  ======================== */
static void vDriveTask(void *arg)
{
    char buf[64];

    for (;;)
    {
        /* wait until Predictor notifies */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        snprintf(buf, sizeof(buf),
                 "R:%5.1f  M:%5.1f  L:%5.1f  |  %s\r\n",
                 g_dist.dR, g_dist.dM, g_dist.dL,
                 g_cmd == CMD_FWD ? "FWD" : "TURN");
        UART0_PutStr(buf);

        if (g_cmd == CMD_FWD)
        {
            WheelForward(RIGHT);  // Move the right wheel forward
            WheelForward(LEFT);   // Move the left wheel forward
        }
        else                                /* CMD_TURN */
        {
            WheelBrake(RIGHT); WheelBrake(LEFT);  // Brake both wheels

            WheelBackward(RIGHT);           // CW point-turn 200 ms
            WheelForward(LEFT);
            Delay_ms(100);
    
            WheelBrake(RIGHT); WheelBrake(LEFT); // Brake after turn
        }
    }
}



int main(void)
{
    /* 16 MHz crystal, no PLL */
    SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC |
                   SYSCTL_OSC_MAIN  | SYSCTL_XTAL_16MHZ);

    UART0_Init();
    HCSR04_Init();
    DirPins_Init();
    EnablePins_Init();

    UART0_PutStr("\r\nFreeRTOS 3-task demo (task notifications)\r\n");

    /* create tasks (stacks = configMINIMAL_STACK_SIZE) */
    xTaskCreate(vReadTask,    "Read",    160, NULL, 3, &hRead);
    xTaskCreate(vPredictTask, "Predict", 160, NULL, 2, &hPredict);
    xTaskCreate(vDriveTask,   "Drive",   160, NULL, 1, &hDrive);

    vTaskStartScheduler();    /* never returns */
    for(;;);
}