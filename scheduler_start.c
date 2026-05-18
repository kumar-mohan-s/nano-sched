/*
 * scheduler_start.c - sched_start() bridge between C and assembly launcher.
 *
 * Kept in its own TU so the optimizer can't inline sched_start_first_task
 * into sched_start and accidentally corrupt the stack frame we're about to
 * hand to the first task.
 */

#include "scheduler.h"

/* Defined in context_switch.s */
extern void sched_start_first_task(void);

void sched_start(void)
{
    /* Pick the highest-priority READY task before we hand off. */
    sched_select_next();

    /* Transfer control - never returns. */
    sched_start_first_task();
}
