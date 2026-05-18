/*
 * scheduler.c Scheduler core (C portion)
 *
 * What lives here: TCB management, task selection, tick handling.
 * What lives in context_switch.s: the PendSV handler and the first-launch
 * trampoline those must manipulate CPU registers that C cannot touch.
 */

#include "scheduler.h"
#include <string.h>

#if defined(__XC32__) || defined(__XC32_VERSION__)
#  include <xc.h>
#elif defined(__SAMC21G18A__) || defined(__ATSAMC21G18A__)
#  include "samc21g18a.h"   /* Atmel START / ASF4 path */
#elif defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_7M__)
#  include "core_cm4.h"
#else
#  error "Include your device header here so IRQn_Type and CMSIS are available."
#endif
/* -------------------------------------------------------------------------- */
static TCB_t     tasks[SCHED_MAX_TASKS];
static uint8_t   task_count    = 0;
static uint8_t   current_idx   = 0;
static volatile uint32_t tick_count = 0;

/* Pointer used by the assembly PendSV handler (extern in scheduler.h).
 * Declared volatile so the compiler never caches it across a call boundary.  */
TCB_t * volatile sched_current_tcb = NULL;
/* -------------------------------------------------------------------------- */
static void idle_task(void *arg)
{
    (void)arg;
    for (;;)
    {
        __WFI();   // sleep until next interrupt - saves power
    }
}
/* ------- stack initialisation --------------------------------------------- */
/*
 * Stack layout after initialisation (addresses grow downward):
 *
 *   HIGH   ------------------------------------------- 
 *         |  xPSR  = 0x01000000  (Thumb bit set)      | hardware frame
 *         |  PC    = task_func                        |
 *         |  LR    = sched_task_exit                  |
 *         |  r12   = 0xCCCCCCCC  (debug sentinel)     |
 *         |  r3    = 0x33333333                       |
 *         |  r2    = 0x22222222                       |
 *         |  r1    = 0x11111111                       |
 *         |  r0    = arg          first argument      |
 *          -------------------------------------------
 *         |  r11   = 0xBBBBBBBB  (debug sentinel)     | software frame
 *         |  r10   = 0xAAAAAAAA                       | (saved by PendSV)
 *         |  r9    = 0x99999999                       |
 *         |  r8    = 0x88888888                       |
 *         |  r7    = 0x77777777                       |
 *         |  r6    = 0x66666666                       |
 *         |  r5    = 0x55555555                       |
 *         |  r4    = 0x44444444  TCB.sp points here   |
 *   LOW    -------------------------------------------
 *
 * On exception entry the CPU *automatically* pushes the hardware frame using
 * the PSP (because threads run in Thread mode with CONTROL.SPSEL=1).
 * PendSV then pushes the software frame (r4 - r11) on top of that.
 * For a newly created task we pre-populate both frames so the first
 * PendSV "restore" path works identically to every subsequent one.
 */
static uint32_t *stack_init(uint32_t *stack_top, TaskFunc_t func, void *arg)
{
    /* Hardware frame — must match the order the CPU pushes on exception  */
    *--stack_top = 0x01000000UL;            /* xPSR: Thumb=1, no exception */
    *--stack_top = (uint32_t)func;          /* PC                          */
    *--stack_top = (uint32_t)sched_task_exit; /* LR: if task returns       */
    *--stack_top = 0xCCCCCCCCUL;            /* r12                         */
    *--stack_top = 0x33333333UL;            /* r3                          */
    *--stack_top = 0x22222222UL;            /* r2                          */
    *--stack_top = 0x11111111UL;            /* r1                          */
    *--stack_top = (uint32_t)arg;           /* r0                          */

    /* Software frame — saved by PendSV on every preemption */
    *--stack_top = 0xBBBBBBBBUL;            /* r11                         */
    *--stack_top = 0xAAAAAAAAUL;            /* r10                         */
    *--stack_top = 0x99999999UL;            /* r9                          */
    *--stack_top = 0x88888888UL;            /* r8                          */
    *--stack_top = 0x77777777UL;            /* r7                          */
    *--stack_top = 0x66666666UL;            /* r6                          */
    *--stack_top = 0x55555555UL;            /* r5                          */
    *--stack_top = 0x44444444UL;            /* r4  ← new PSP               */

    return stack_top;
}
/* -------------------------------------------------------------------------- */
void sched_init(uint32_t cpu_hz)
{
    memset(tasks, 0, sizeof(tasks));

    /*
     * Disable interrupts now.  SYS_Initialize() (MCC) already called
     * __enable_irq(), so without this, SysTick could fire between
     * SysTick_Config() and sched_start(), hitting PendSV with
     * sched_current_tcb == NULL → HardFault.
     * sched_start_first_task() re-enables interrupts via CPSIE I just
     * before jumping to the first task.
     */
    __disable_irq();

    /*
     * IMPORTANT ORDER: SysTick_Config() internally calls
     * NVIC_SetPriority(SysTick_IRQn, lowest).  Our priority overrides
     * must come AFTER SysTick_Config(), not before.
     */
    SysTick_Config(cpu_hz / SCHED_TICK_HZ);

    /* PendSV = absolute lowest priority (3 on M0+ with 2 priority bits).
     * Every other ISR finishes before the context switch runs.          */
    NVIC_SetPriority(PendSV_IRQn,  (1u << __NVIC_PRIO_BITS) - 1u);

    /* SysTick one step above PendSV (priority 2).
     * SysTick_Config() set it to 3; we upgrade it here so SysTick can
     * always pend a switch — it won't be blocked by its own pending state.*/
    NVIC_SetPriority(SysTick_IRQn, (1u << __NVIC_PRIO_BITS) - 2u);

    /* Always register an idle task so sched_select_next() always finds
     * something runnable even if every user task is sleeping.          */
    sched_task_create(idle_task, NULL, SCHED_MAX_PRIORITY, "idle");
}
/* -------------------------------------------------------------------------- */
int sched_task_create(TaskFunc_t func, void *arg, uint8_t priority, const char *name)
{
    if (task_count >= SCHED_MAX_TASKS) return -1;
    if (priority > SCHED_MAX_PRIORITY)  priority = SCHED_MAX_PRIORITY;

    TCB_t *t = &tasks[task_count];
    t->id       = task_count;
    t->priority = priority;
    t->state    = TASK_READY;
    t->name     = name;
    t->delay_ticks = 0;

    /* stack_top: one past the last element (stack grows downward) */
    uint32_t *top = &t->stack[SCHED_STACK_WORDS];
    t->sp = stack_init(top, func, arg);

    return task_count++;
}
/* -------------------------------------------------------------------------- */
/* -- scheduler heart: pick the next TCB ------------------------------------ */
/*
 * sched_select_next ? called from PendSV (assembly); updates sched_current_tcb.
 *
 * Algorithm:
 *   1. Preempted task: RUNNING ? READY (unless it blocked/suspended itself).
 *   2. Scan all TCBs for the lowest priority number (= highest urgency)
 *      among READY tasks.
 *   3. Round-robin: start the search one position past current so that
 *      equal-priority tasks share the CPU fairly across consecutive ticks.
 *
 * Why PendSV calls this in C not assembly: the selection logic is complex
 * enough that writing it in Thumb-only M0+ assembly would be error-prone
 * and hard to maintain.  The overhead is a few dozen cycles ? negligible.
 */
void sched_select_next(void)
{
    /* Mark preempted task as ready so it re-enters the runnable pool. */
    if (tasks[current_idx].state == TASK_RUNNING)
    {
        tasks[current_idx].state = TASK_READY;
    }
 
    /* Pass 1: find the best (lowest-number) priority in the ready pool. */
    uint8_t best_prio = 0xFFu;
    for (uint8_t i = 0; i < task_count; i++)
    {
        if (tasks[i].state == TASK_READY && tasks[i].priority < best_prio)
        {
            best_prio = tasks[i].priority;
        }
    }
 
    /*
     * Pass 2: starting ONE past current, find the first READY task at
     * best_prio.  The loop runs up to task_count steps so it wraps back
     * to current if no other candidate exists at that priority
     * which correctly keeps the current task running in that case.
     *
     * FIX: track whether we actually found a candidate.
     * Without this flag, if the loop exits without break (no READY task),
     * current_idx is unchanged and the unconditional TASK_RUNNING line
     * below would re-promote a BLOCKED task back to running ? silently
     * discarding whatever delay it set in sched_delay().
     */
    uint8_t found = 0;
    for (uint8_t i = 1; i <= task_count; i++)
    {
        uint8_t idx = (current_idx + i) % task_count;
        if (tasks[idx].state == TASK_READY && tasks[idx].priority == best_prio)
        {
            current_idx = idx;
            found = 1;
            break;
        }
    }
 
    /*
     * Defensive fallback: no READY task found at all.
     * Should not happen in normal operation because idle_task (id=0,
     * created in sched_init) is always READY.  Guards against the case
     * where idle is accidentally suspended via sched_task_suspend(0).
     */
    if (!found)
    {
        tasks[0].state = TASK_READY;   /* force idle READY ? id 0, always exists */
        current_idx    = 0;
    }
 
    tasks[current_idx].state = TASK_RUNNING;
    sched_current_tcb = &tasks[current_idx];
}
/* -- tick handler (called from SysTick_Handler) ---------------------------- */
void sched_tick(void)
{
    tick_count++;

    /* Decrement sleep counters and unblock tasks whose time has expired. */
    for (uint8_t i = 0; i < task_count; i++)
    {
        if (tasks[i].state == TASK_BLOCKED && tasks[i].delay_ticks > 0)
        {
            if (--tasks[i].delay_ticks == 0)
            {
                tasks[i].state = TASK_READY;
            }
        }
    }

    /* Set PendSV pending.  It won't fire until SysTick returns because
     * PendSV has lower priority — the CPU services higher-priority
     * exceptions first, then drains to PendSV.  This is the key reason
     * we decouple the tick from the context switch. */
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}
/* -- SysTick ISR ----------------------------------------------------------- */
void SysTick_Handler(void)
{
    sched_tick();
}
/* -- public helper API ----------------------------------------------------- */
void sched_delay(uint32_t ticks)
{
    if (ticks == 0) return;

    __disable_irq();
    tasks[current_idx].delay_ticks = ticks;
    tasks[current_idx].state = TASK_BLOCKED;
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk; /* pend while IRQs are still off  */
    __enable_irq(); /* PendSV fires here ? context switch happens now  */

    /* Compiler barrier: prevent the optimizer from hoisting code past the
        point where we've handed control away. */
    __DSB();
    __ISB();
}
/* -------------------------------------------------------------------------- */
void sched_yield(void)
{
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
    __DSB();
    __ISB();
}
/* -------------------------------------------------------------------------- */
void sched_task_suspend(uint8_t id)
{
    if (id >= task_count) return;
    __disable_irq();
    tasks[id].state = TASK_SUSPENDED;
    __enable_irq();
    if (id == current_idx) sched_yield();
}
/* -------------------------------------------------------------------------- */
void sched_task_resume(uint8_t id)
{
    if (id >= task_count) return;
    __disable_irq();
    if (tasks[id].state == TASK_SUSPENDED) tasks[id].state = TASK_READY;
    __enable_irq();
}
/* -------------------------------------------------------------------------- */
void sched_task_exit(void)
{
    /* Mark task suspended so it's never scheduled again.               */
    __disable_irq();
    tasks[current_idx].state = TASK_SUSPENDED;
    __enable_irq();
    sched_yield();
    for (;;) {} /* should never reach here */
}
/* -------------------------------------------------------------------------- */
uint32_t sched_get_tick(void)
{
    return tick_count;
}
/* -------------------------------------------------------------------------- */