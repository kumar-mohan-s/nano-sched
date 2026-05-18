/*
 * scheduler.h - Priority-based preemptive RTOS kernel
 *
 * Targets: ARM Cortex-M0+ (SAMC21) and Cortex-M4
 *
 * Design:
 *   - Fixed priorities: 0 = highest, MAX_PRIORITY = lowest
 *   - Round-robin among tasks sharing the same priority
 *   - SysTick drives the tick; PendSV (lowest hw priority) does the switch
 *   - Tasks run on PSP; kernel/interrupts run on MSP
 */

#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h> 

/* -- tunables ------------------------------------------------------------- */
#define SCHED_MAX_TASKS     8
#define SCHED_STACK_WORDS   256     /* 1 KB per task (256 � 4-byte words)  */
#define SCHED_MAX_PRIORITY  7       /* 0 = highest; 7 = lowest               */
#define SCHED_TICK_HZ       1000    /* SysTick rate in Hz                    */
/* -- task states ---------------------------------------------------------- */
typedef enum 
{
    TASK_READY     = 0,
    TASK_RUNNING   = 1,
    TASK_BLOCKED   = 2,   /* sleeping via sched_delay()          */
    TASK_SUSPENDED = 3,   /* explicit suspend/resume             */
} TaskState_t;
/* -- task function prototype ---------------------------------------------- */
typedef void (*TaskFunc_t)(void *arg);

/*
 * TCB - Task Control Block
 *
 * sp MUST be the first field; the assembly PendSV handler loads it with a
 * bare LDR r0, [tcb_ptr] (offset 0) ? any reorder breaks the switch.
 */
typedef struct
{
    uint32_t    *sp;                        /* [offset 0] saved PSP           */
    TaskState_t  state;
    uint8_t      priority;
    uint8_t      id;
    uint8_t      _pad;
    uint32_t     delay_ticks;
    const char  *name;
    uint32_t     stack[SCHED_STACK_WORDS];  /* task-private stack            */
} TCB_t;

/* Safety: sp must stay at byte offset 0.
 * context_switch.S uses STR/LDR r0,[tcb_ptr,#0] with no offset.
 * If anything is placed before sp this assert fires at compile time. */
_Static_assert(offsetof(TCB_t, sp) == 0,
    "TCB_t.sp must be at byte offset 0 ? context_switch.S depends on it");
/* -- public API ----------------------------------------------------------- */
/*
 * sched_init - call once before creating any tasks.
 * cpu_hz: SystemCoreClock value (e.g. 48000000 for SAMC21 @ 48 MHz).
 */
void sched_init(uint32_t cpu_hz);

/*
 * sched_task_create ? register a task; returns task id or -1 on error.
 * priority: 0 = highest.  func must never return; call sched_task_exit().
 */
int sched_task_create(TaskFunc_t func, void *arg, uint8_t priority, const char *name);

/* sched_start - hand control to the scheduler; never returns. */
void sched_start(void);

/* sched_delay - block calling task for 'ticks' SysTick periods. */
void sched_delay(uint32_t ticks);

/* sched_yield - voluntarily give up the CPU slice. */
void sched_yield(void);

/* sched_task_suspend / sched_task_resume - by task id. */
void sched_task_suspend(uint8_t id);
void sched_task_resume(uint8_t id);

/* sched_task_exit - call if a task function wants to terminate. */
void sched_task_exit(void);

/* sched_get_tick - monotonic tick counter (wraps at 2^32). */
uint32_t sched_get_tick(void);

/* -- symbols shared with context_switch.s --------------------------------- */
extern TCB_t * volatile sched_current_tcb;   /* pointer to running TCB       */

/* Called from PendSV to select the next TCB and update sched_current_tcb.   */
void sched_select_next(void);

/* Called from SysTick_Handler. */
void sched_tick(void);

#endif /* SCHEDULER_H */