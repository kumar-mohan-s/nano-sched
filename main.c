/*
 * main.c - RTOS scheduler demo, SAMC21J18A Xplained Pro
 *          100% standalone - no MCC, no Harmony, no IDE required.
 *
 * -----------------------------------------------------------------------------
 * WHAT THIS FILE DOES (top to bottom)
 *
 *   1. PORT driver  - direct register access to PA27 (LED0, active-LOW).
 *   2. Three tasks  - prove preemption, priority, and round-robin.
 *   3. main()       - boot sequence: clock -> scheduler -> start.
 *   4. HardFault    - overrides the XC32 startup's weak default.
 *
 * -----------------------------------------------------------------------------
 * HOW THE XC32 STARTUP CHAIN WORKS (no MCC version)
 *
 *   Power-on reset
 *        |
 *        v
 *   Reset_Handler()                 <- provided by XC32 startup library
 *        |  copies .data segment (initialised globals) from flash to RAM
 *        |  zeros  .bss  segment (uninitialised globals)
 *        |  calls  __libc_init_array() for C++ static constructors
 *        |
 *        v
 *   main()                          <- our code starts here
 *        |  clock_init_48mhz()      -> 4 MHz -> 48 MHz
 *        |  sched_init(48 MHz)      -> SysTick + NVIC setup
 *        |  sched_task_create() x3
 *        |  sched_start()           -> never returns
 *        v
 *   [task_high / task_med / task_low / idle_task]
 *        |
 *        |  SysTick_Handler() fires every 1 ms
 *        |       -> sched_tick() decrements sleep counters
 *        |       -> sets PENDSVSET in SCB->ICSR
 *        |
 *        v  (after SysTick returns)
 *   PendSV_Handler()
 *        -> saves r4-r11 to current PSP stack
 *        -> calls sched_select_next()
 *        -> loads r4-r11 from next PSP stack
 *        -> BX lr (EXC_RETURN 0xFFFFFFFD) -> CPU restores r0-r3,r12,LR,PC,xPSR
 *
 * -----------------------------------------------------------------------------
 * PORT PERIPHERAL - how GPIOs work on SAMC21
 *
 *   SAMC21 has one PORT peripheral at base address 0x41000000.
 *   It is split into groups of 32 pins: GROUP[0] = PORTA, GROUP[1] = PORTB.
 *
 *   Each group has these write-only shortcut registers (no read-modify-write
 *   needed - the hardware does it atomically):
 *
 *     DIRSET   : write a 1 to any bit -> that pin becomes an output
 *     DIRCLR   : write a 1 to any bit -> that pin becomes an input
 *     OUTSET   : write a 1 -> output HIGH  (LED OFF, because active-LOW)
 *     OUTCLR   : write a 1 -> output LOW   (LED ON)
 *     OUTTGL   : write a 1 -> toggle (flip current state)
 *
 *   Why use DIRSET/OUTSET instead of DIRSET|=...?
 *     Read-modify-write is not atomic on Cortex-M without disabling interrupts.
 *     A SysTick/PendSV firing between the read and the write would see
 *     stale data.  OUTSET/OUTCLR write only the bits you name - no read step.
 *
 *   LED0 on SAMC21J18A Xplained Pro is on PA27.
 *   PORT_PA27 = (1u << 27) - defined in the device PIO header via <xc.h>.
 */

#include <xc.h>
#include "system.h"
#include "scheduler.h"

/* -- LED driver (PA27, active-LOW) ----------------------------------------  */
static inline void led_init(void)
{
    PORT_REGS->GROUP[0].PORT_DIRSET = PORT_PA15;  /* PA27 -> output */
    PORT_REGS->GROUP[0].PORT_OUTSET = PORT_PA15;  /* HIGH -> LED off at boot */
}

static inline void led_on(void)
{
    PORT_REGS->GROUP[0].PORT_OUTCLR = PORT_PA15;  /* LOW  -> LED on */
}

static inline void led_off(void)
{
    PORT_REGS->GROUP[0].PORT_OUTSET = PORT_PA15;  /* HIGH -> LED off */
}

static inline void led_toggle(void)
{
    PORT_REGS->GROUP[0].PORT_OUTTGL = PORT_PA15;
}
/* -----------------------------------------------------------------------------
 * TASKS
 *
 * Each task is an infinite loop that never returns.  It calls sched_delay()
 * to block itself for N ticks (N ms at 1 kHz SysTick), which:
 *   1. Sets the task state to TASK_BLOCKED.
 *   2. Stores the remaining tick count.
 *   3. Sets PENDSVSET to trigger an immediate context switch away.
 *
 * When the SysTick handler counts down to 0, it transitions the task back
 * to TASK_READY.  The next PendSV then picks it up according to priority.
 *
 * PRIORITY MODEL
 *   Lower number = higher urgency.
 *   task_high (0) always runs before task_med (1) when both are READY.
 *   task_low  (2) only gets the CPU when the other two are sleeping.
 *   idle_task (7) is created automatically by sched_init() - runs only
 *                  when all user tasks are BLOCKED, executes WFI to save power.
 *
 * HOW TO VERIFY PREEMPTION ON THE BOARD
 *   1. Flash and watch the LED blink at ~5 Hz (100 ms toggle).
 *   2. In the debugger, pause anywhere inside task_low's for(;;) loop.
 *   3. Resume.  task_high must still blink on time - it preempts task_low
 *      every 100 ms regardless.  task_low resumes from the exact instruction
 *      it was paused at once task_high and task_med sleep again.
 * -------------------------------------------------------------------------- */

/*
 * task_high - priority 0 (highest user priority)
 *
 * Toggles LED every 100 ms.  This demonstrates that a high-priority task
 * wakes from sleep and immediately preempts lower-priority tasks, even if
 * they are in the middle of executing.
 *
 * Timeline:
 *   t=0   : task_high calls sched_delay(100) -> BLOCKED, switches to task_med
 *   t=100 : SysTick unblocks task_high -> READY
 *   t=101 : next PendSV -> sched_select_next sees priority 0 -> switches to task_high
 *   t=101 : task_high wakes, toggles LED, calls sched_delay(100) again
 */
static void task_high(void *arg)
{
    (void)arg;
    led_init();

    for (;;)
    {
        led_toggle();
        sched_delay(100);          /* sleep 100 ms, then repeat */
    }
}

/*
 * task_med - priority 1
 *
 * Counts loop iterations and stores them in a volatile variable.
 * You can watch 'count' in a debugger live expression.
 *
 * This task sleeps for 500 ms between prints.  During those 500 ms,
 * task_high will wake up and preempt five times.
 *
 * If task_high were NOT preempting correctly, task_med would get the CPU
 * for the full 500 ms uninterrupted - the LED would not blink.
 */
static void task_med(void *arg)
{
    (void)arg;
    volatile uint32_t count = 0;   /* watch this in debugger live view */

    for (;;) {
        count++;
        sched_delay(500);
    }
}

/*
 * task_low - priority 2 (lowest user priority)
 *
 * Spins forever doing arithmetic - never calls sched_delay().
 * It only gets CPU time when both task_high and task_med are sleeping.
 * SysTick preempts it every 1 ms (via PendSV) regardless.
 *
 * 'work' is volatile so the compiler cannot optimise the loop away.
 * Watch its increment rate in a debugger - it should be much slower
 * than raw 48 MHz counting because it only runs during task_high/med sleep windows.
 *
 * Specifically:
 *   - task_high sleeps 100 ms, task_med sleeps 500 ms.
 *   - In any 500 ms window task_low can run for at most 500 - 100 = 400 ms
 *     (400 ms / 500 ms = 80% CPU).  If you see >80% it means a higher-priority
 *     task is not waking as scheduled - scheduler bug.
 */
static void task_low(void *arg)
{
    (void)arg;
    volatile uint32_t work = 0;

    for (;;)
    {
        work++;
    }
}
/* -----------------------------------------------------------------------------
 * main - boot sequence
 * -------------------------------------------------------------------------- */
int main(void)
{
    /*
     * 1. Clock: switch OSC48M from 4 MHz (reset default) to 48 MHz.
     *
     *    This MUST happen before sched_init() because sched_init() calls
     *    SysTick_Config(SystemCoreClock / 1000) to set a 1 ms tick.
     *    If SystemCoreClock is wrong, the tick period is wrong.
     *
     *    clock_init_48mhz() also sets SystemCoreClock = 48000000.
     *    See system.c for the register-level walkthrough.
     */
    clock_init_48mhz();

    /*
     * 2. Scheduler init: configure SysTick + NVIC priorities + idle task.
     *
     *    sched_init() calls __disable_irq() internally to prevent SysTick
     *    from firing before sched_start() sets up sched_current_tcb.
     *    Interrupts are re-enabled inside sched_start_first_task() via CPSIE I.
     *
     *    See scheduler.c: sched_init() for the full explanation.
     */
    sched_init(SystemCoreClock);

    /*
     * 3. Create tasks.
     *
     *    sched_task_create() initialises a TCB and pre-builds a fake
     *    hardware+software stack frame so the first PendSV restore path
     *    works identically to every subsequent one.
     *
     *    Tasks are not running yet - they are TASK_READY in the pool.
     *    sched_start() selects the first one and jumps to it.
     */
    sched_task_create(task_high, NULL, 0, "high");
    sched_task_create(task_med,  NULL, 1, "med");
    sched_task_create(task_low,  NULL, 2, "low");

    /*
     * 4. Hand control to the scheduler.  Never returns.
     *
     *    sched_start() calls sched_select_next() (picks task_high, priority 0),
     *    then calls sched_start_first_task() (assembly) which:
     *      - Sets PSP to task_high's pre-built stack frame
     *      - Switches Thread mode to PSP  (MSR CONTROL, #2)
     *      - Manually pops the hardware frame fields from PSP
     *      - Enables interrupts             (CPSIE I)
     *      - Branches to task_high         (BX r5)
     */
    sched_start();

    /* Unreachable - satisfies compiler's "main should return int" */
    return 0;
}
/* -----------------------------------------------------------------------------
 * HardFault_Handler
 *
 * XC32's startup library (startup_atsamc21j18a.c, auto-linked) defines a
 * WEAK HardFault_Handler that just spins in while(1).  Our STRONG definition
 * here overrides it - the linker always picks the non-weak symbol.
 *
 * WHY HARDFAULTS HAPPEN IN AN RTOS
 *
 *   The most common faults when writing a scheduler from scratch:
 *
 *   1. NULL TCB dereference in PendSV
 *      Symptom : fault immediately after sched_init().
 *      Cause   : SysTick fired between SysTick_Config() and sched_start(),
 *                PendSV ran with sched_current_tcb == NULL.
 *      Fix     : __disable_irq() in sched_init() (already done).
 *
 *   2. Stack overflow
 *      Symptom : fault deep inside a task, seemingly random.
 *      Cause   : task stack (SCHED_STACK_WORDS x 4 bytes) is too small.
 *      Fix     : increase SCHED_STACK_WORDS in scheduler.h.
 *
 *   3. Misaligned PSP
 *      Symptom : fault on exception entry (UsageFault on M4; HardFault on M0+).
 *      Cause   : PSP is not 8-byte aligned when the CPU pushes the hw frame.
 *      Fix     : ensure stack top is 8-byte aligned (use __attribute__((aligned(8)))).
 *
 *   4. Wrong EXC_RETURN value
 *      Symptom : fault on BX lr in PendSV.
 *      Cause   : lr was clobbered before BX.  Common mistake: POP {lr} is
 *                invalid on M0+ - must use POP {r0}; MOV lr, r0.
 *
 * HOW TO DEBUG
 *
 *   EXC_RETURN is in LR when the fault fires.
 *   Bit 2 of EXC_RETURN:
 *     1 - faulted from Thread mode using PSP  (inside a task)
 *     0 - faulted from Handler mode using MSP (inside an ISR/PendSV itself)
 *
 *   We use a C branch (not IT/ITE - those are Thumb-2 / M4 only) to pick
 *   the right stack pointer, then read the stacked PC (sp[6]).
 *
 *   In the debugger: break on the for(;;) and inspect 'fault_pc'.  Open the
 *   Disassembly window, go to that address - that instruction caused the fault.
 * -------------------------------------------------------------------------- */
void HardFault_Handler(void)
{
    /* Read EXC_RETURN from LR before any C function call overwrites it */
    uint32_t exc_return;
    __asm volatile ("MOV %0, lr" : "=r" (exc_return));

    volatile uint32_t *sp;

    /*
     * EXC_RETURN bit 2:
     *   1 - Thread mode, PSP  -> task caused the fault
     *   0 - Handler mode, MSP -> fault inside an ISR (e.g. PendSV bug)
     *
     * M0+ NOTE: No IT/ITE blocks allowed.  Use a plain C if/else.
     */
    if (exc_return & 0x4u)
    {
        __asm volatile ("MRS %0, PSP" : "=r" (sp));
    }
    else
    {
        __asm volatile ("MRS %0, MSP" : "=r" (sp));
    }

    /*
     * Hardware exception frame layout on the stack (auto-pushed by CPU):
     *
     *   sp[0] = r0        (argument / return value at fault time)
     *   sp[1] = r1
     *   sp[2] = r2
     *   sp[3] = r3
     *   sp[4] = r12
     *   sp[5] = LR        (link register - which function were we in?)
     *   sp[6] = PC        <- ADDRESS OF THE FAULTING INSTRUCTION
     *   sp[7] = xPSR      (processor status - thumb bit, exception number)
     *
     * Read these into volatile variables so the debugger can see them
     * even with optimisation enabled.
     */
    volatile uint32_t stacked_r0   = sp[0];
    volatile uint32_t stacked_lr   = sp[5];
    volatile uint32_t stacked_pc   = sp[6];   /* FAULTING INSTRUCTION HERE */
    volatile uint32_t stacked_xpsr = sp[7];

    (void)stacked_r0;
    (void)stacked_lr;
    (void)stacked_pc;
    (void)stacked_xpsr;

    /* Set a breakpoint on this line.  Inspect the variables above. */
    for (;;)
    {

    }
}