/*
 * system.h -- SAMC21J18A standalone system declarations
 *
 * Include this wherever you need SystemCoreClock or clock_init_48mhz().
 * Everything else (register structs, CMSIS intrinsics) comes from <xc.h>
 * which is included by scheduler.h included by main.c.
 */

#ifndef SYSTEM_H
#define SYSTEM_H

#include <stdint.h>

/*
 * SystemCoreClock -- current CPU frequency in Hz.
 *
 * This is the CMSIS standard.  SysTick_Config() and any delay-loop code
 * reads this to compute timing.
 *
 * Set to 4 MHz (reset default) at startup; updated to 48 MHz by
 * clock_init_48mhz().
 */
extern uint32_t SystemCoreClock;

/*
 * clock_init_48mhz -- switch OSC48M from reset�12 (4 MHz) to full 48 MHz.
 *
 * Call once at the very top of main(), before sched_init().
 * Sets NVM wait states, reconfigures OSC48MDIV, and routes GCLK0
 * through OSC48M undivided.
 */
void clock_init_48mhz(void);

/* CMSIS stub -- no dynamic clock switching in this project */
void SystemCoreClockUpdate(void);

#endif /* SYSTEM_H */