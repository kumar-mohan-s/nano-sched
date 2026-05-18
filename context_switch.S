/*
 * context_switch.S - PendSV handler + first-task launcher
 *
 * Two separate implementations live here, selected at assemble time:
 *   - Cortex-M0/M0+ (SAMC21):  .arch armv6-m   (Thumb-only)
 *   - Cortex-M3/M4/M7:         .arch armv7-m   (Thumb-2)
 *
 * Why PendSV for context switching?
 *   PendSV is "permanently pending" - it sits at the bottom of the exception
 *   priority stack.  When SysTick (or any ISR) sets PENDSVSET, the CPU
 *   doesn't switch immediately; it finishes the higher-priority ISR first,
 *   then "falls through" to PendSV.  This guarantees the switch never
 *   interrupts another interrupt - no tail-chaining hazards.
 *
 * Register ownership during exception entry (automatic CPU push using PSP):
 *   r0-r3, r12, LR, PC, xPSR  <- CPU saves these automatically to PSP
 *   r4-r11                     <- software (we) must save these
 *   LR in the handler holds EXC_RETURN (0xFFFFFFFD = return Thread/PSP)
 *
 * M0+ constraint that drives the extra MOV instructions:
 *   STMDB / LDMIA on M0+ only work with r0-r7 in the register list.
 *   To save r8-r11 we must first MOV them into low registers, then store.
 *   The M4 path avoids this with a single STMDB r0!, {r4-r11}.
 */
    
//ARM v6-M Architecture Reference Manual, refer to programmers model chapter 3.4

    .syntax unified		/* tell xc32 assembler to use the "unified" 
				assembler language - (2) types
				unified - standardized single syntax for both ARM and thumb 
				divided - old language, seperate syntax for ARM and thumb */

    .thumb			/* Switches the assembler to thumb or thumb-2
				if the target device architecture is Cortex-M v6, then THUMB mode only
				if the target device architecture is Cortex-M v7 or higher, then THUMB mode or THUMB2 mode 
				works fine for Cortex-A and Cortex-R aswell */
    // .arm			/* works only for cortex - A or cortex - R */

    // .thumb			/* works for cortex-A or cortex-M or cortex-R */
    .extern sched_current_tcb   /* TCB_t * volatile - TCB.sp is at offset 0 */
    .extern sched_select_next   /* void (void)                              */

/* -----------------------------------------------------------------------------
 * Cortex-M0 / M0+ (ARMv6-M - SAMC21)
 * -------------------------------------------------------------------------- */
#if defined(__ARM_ARCH_6M__)

/* -- PendSV_Handler (M0+) -------------------------------------------------- */
    .global PendSV_Handler
    .type   PendSV_Handler, %function
    .thumb_func
PendSV_Handler: 

    /* -- 1. Disable interrupts for the entire switch ----------------------- */
    
    CPSID   I	
    /*
        - M0+ has no BASEPRI.  
        - CPSID I masks everything except NMI and HardFault.
        - We must keep interrupts off until we've updated PSP, 
        - otherwise an ISR could fire with a half-updated stack frame.
        - Executing the instruction CPSID i sets PRIMASK.PM to 1.
        - Executing the instruction CPSIE i sets PRIMASK.PM to 0.
        - CPSID means Change Processor State Interrupt Disable
        - CPSIE means Change Processor State Interrupt Enable
        - to globally disable interrupts quickly and efficiently, 
        - a special internal register called PRIMASK (Priority Mask).
        - CPSID i sets the PRIMASK register to 1.
        - When PRIMASK is 1, the processor blocks (masks) all configurable exceptions and interrupts.
        - Only highly critical, HardFault or a NMI can break through when CPSID i is active.
        - CPSIE i (Change Processor State Interrupt Enable), which clears PRIMASK back to 0 and turns interrupts back on.
    */

    /* -- 2. Read current task's PSP ---------------------------------------- */
    /*
        MRS and MSR are instructions which is used to move data from
        GP(General Purpose Registers = R0 - R12) to
        SPR(Special Purpose Registers = PSP, MSP,..)
        MRS = Move Register from Special Register, ex: MRS r0, PSP - copies PSP to r0 - basically SR read operation
        MSR = Move Special Register from Register, ex MSR PSP, r0 - copies r0 to PSP - basically SR write operation
    */
    MRS	r0, PSP

    /* -- 3. Save r4-r11 onto the current task's PSP stack ---------------
     *
     * We decrement r0 first so we can use positive offsets for clarity.
     * M0+: r8-r11 must be moved to low registers before we can STR them.
     *
     * Stack layout after this block (grows downward, r0 = new PSP):
     *   [r0+ 0] r4
     *   [r0+ 4] r5
     *   [r0+ 8] r6
     *   [r0+12] r7
     *   [r0+16] r8
     *   [r0+20] r9
     *   [r0+24] r10
     *   [r0+28] r11  */
    SUBS    r0, r0, #32     //make room for 8 registers each 4bytes wide

    STR     r4, [r0, #0]    //r4 is copied to r0
    STR     r5, [r0, #4]    //r5 is copied to r0+4.offset
    STR     r6, [r0, #8]    //r6 is copied to r0+8.offset
    STR     r7, [r0, #12]   //r6 is copied to r0+12.offset
    //r8 can't be accesed directly, so stage the R8 - R11 higher registers to lower registers
    MOV     r4, r8  //r08 is copied to r04
    MOV     r5, r9  //r09 is copied to r05
    MOV     r6, r10 //r10 is copied to r06
    MOV     r7, r11 //r11 is copied to r07
    STR     r4, [r0, #16]   //now copy r04(r08) to r0+16.offset
    STR     r5, [r0, #20]   //now copy r05(r09) to r0+20.offset
    STR     r6, [r0, #24]   //now copy r06(r10) to r0+24.offset
    STR     r7, [r0, #28]   //now copy r07(r11) to r0+28.offset
    
    /* -- 4. Save new PSP into current TCB -------------------------------
     *
     * TCB_t.sp is at byte offset 0 (enforced by the header's static_assert).
     * We push r0 (new PSP) and lr (EXC_RETURN) onto the MSP stack before
     * calling sched_select_next because BL overwrites LR. */
    PUSH    {r0, lr}	/* Pushes r0 and LR to MSP stack */
    LDR     r1, =sched_current_tcb  /* Loads RAM address and actual address of TCB to RAM */
    LDR     r1, [r1]	/* r1 = derefrence sched_current_tcb (function pointer) */
    POP     {r0, r2}	/*  pop R0 and EXC_RETURN. R1 is not popped here, if it done the above written R1 will be overwritten */
    STR     r0, [r1, #0]    /* current_tcb->sp = saved PSP */

    /* -- 5. Select next task ---------------------------------------------
     *
     * sched_select_next() updates sched_current_tcb to point at the new
     * TCB and sets its state to TASK_RUNNING.  We save/restore LR
     * (EXC_RETURN) around the call because BL clobbers it.                 */
    MOV     lr, r2  /* restore EXC_RETURN to LR             */
    PUSH    {lr}    /* saving LR to the stack */
    BL      sched_select_next	/* Calling the C Scheduler Function */
    POP     {r0}
    MOV     lr, r0  /* EXC_RETURN back in LR */

    /* -- 6. Load new task's PSP and restore r4-r11 -----------------------
     *
     * We must restore r8-r11 before r4-r7 because we use r4-r7 as the
     * staging area for the high registers.                                 */
    LDR     r1, =sched_current_tcb
    LDR     r1, [r1]	/* r1 = new TCB */
    LDR     r0, [r1, #0]    /* r0 = new PSP */

    LDR     r4, [r0, #16]   /* restoring r8-r11 via r4-r7 staging */
    LDR     r5, [r0, #20]
    LDR     r6, [r0, #24]
    LDR     r7, [r0, #28]
    MOV     r8,  r4
    MOV     r9,  r5
    MOV     r10, r6
    MOV     r11, r7

    LDR     r4, [r0, #0]    /* restore r4-r7 */
    LDR     r5, [r0, #4]
    LDR     r6, [r0, #8]
    LDR     r7, [r0, #12]

    ADDS    r0, r0, #32	/* advance past software frame */
    MSR     PSP, r0 /* install new PSP */

    /* -- 7. Re-enable interrupts and return -----------------------------
     *
     * BX lr with EXC_RETURN = 0xFFFFFFFD tells the CPU:
     *   - Return to Thread mode
     *   - Use PSP as stack pointer
     *   - Restore r0-r3, r12, LR, PC, xPSR from PSP (hardware frame)       */
    CPSIE   I
    BX      lr

    .size PendSV_Handler, . - PendSV_Handler
/* -- sched_start_first_task (M0+) ------------------------------------------ */
/*
 * Called once from sched_start() (C).  Manually loads the first task's
 * hardware frame and branches to its entry point without going through
 * PendSV - avoiding the chicken-and-egg problem of "what do I save before
 * the first task has ever run?"
 *
 * After sched_init() + sched_task_create(), sched_current_tcb already points
 * at the first chosen TCB (set by sched_select_next() in sched_start()).
 * TCB.sp points to the bottom of the pre-built software frame; adding 32
 * skips it and lands us at the hardware frame.
 *
 * We then manually pop the hardware frame from PSP and branch to PC.
 * POP {r0-r5} extracts:  r0(arg) r1 r2 r3 r12(->r4) LR(->r5)
 * POP {r3}               extracts the saved PC
 * POP {r2}               discards xPSR
 */
    .global sched_start_first_task
    .type   sched_start_first_task, %function
    .thumb_func
sched_start_first_task:

    LDR     r0, =sched_current_tcb
    LDR     r0, [r0]            /* r0 = sched_current_tcb                   */
    LDR     r0, [r0, #0]        /* r0 = TCB.sp (bottom of software frame)   */

    ADDS    r0, r0, #32         /* skip software frame, point at hw frame   */
    MSR     PSP, r0             /* set PSP to top of hardware frame         */

    /* Switch Thread mode to PSP (CONTROL.SPSEL = 1).
     * After ISB the CPU uses PSP for stack operations.                */
    MOVS    r0, #2
    MSR     CONTROL, r0
    ISB

    /* Pop hardware frame fields from PSP into registers.
     * On M0+ POP uses PSP in Thread mode.                                    */
    POP     {r0, r1, r2, r3}    /* r0=arg r1=0x11 r2=0x22 r3=0x33             */
    POP     {r4, r5}            /* r4=r12(sentinel) r5=LR(sched_task_exit)    */
    MOV     lr, r5              /* restore LR so task can return cleanly      */
    POP     {r5}                /* r5 = saved PC (task entry point)           */
    POP     {r4}                /* discard xPSR                               */

    CPSIE   I                   /* enable interrupts - SysTick can now fire   */
    BX      r5                  /* jump to task; never returns here           */

    .size sched_start_first_task, . - sched_start_first_task
/* ----------------------------------------=============================
 * Cortex-M3 / M4 / M7 path  (ARMv7-M / ARMv7E-M)
 * ----------------------------------------=============================
 *
 * Key differences from M0+:
 *   - STMDB r0!, {r4-r11}  can save all 8 software regs in one instruction
 *   - LDMIA r0!, {r4-r11}  restores them symmetrically
 *   - BASEPRI available (mask specific priority levels, not all interrupts)
 *   - M4F: FPU registers (s16-s31) must also be saved if used by the task
 *          (s0-s15 and FPSCR are saved automatically by the CPU on M4F)
 */
#elif defined(__ARM_ARCH_7M__) || defined(__ARM_ARCH_7EM__)

    .global PendSV_Handler
    .type   PendSV_Handler, %function
    .thumb_func
PendSV_Handler:

    CPSID   I

    MRS     r0, PSP
    ISB                         /* ensure PSP read is complete before use */

    /* Save r4-r11 - single instruction on M4 (vs. 12 instructions on M0+) */
    STMDB   r0!, {r4-r11}

#if defined(__ARM_FP)
    /* Cortex-M4F / M7: also save FPU callee-saved registers (s16-s31).
     * s0-s15 and FPSCR are part of the hardware frame the CPU already
     * saved.  We only need to push the upper half that the ABI says we own.
     * Check CONTROL.FPCA to avoid unnecessary FPU context saves on tasks
     * that never touched the FPU.                                      */
    TST     lr, #0x10           /* EXC_RETURN bit 4: 0 = FPU frame used */
    IT      EQ
    VSTMDBEQ r0!, {s16-s31}
#endif

    /* Save new PSP into current TCB */
    LDR     r3, =sched_current_tcb
    LDR     r2, [r3]
    STR     r0, [r2, #0]        /* current_tcb->sp = adjusted PSP */

    /* Call scheduler - push r3 (ptr-to-ptr) and EXC_RETURN to MSP */
    STMDB   sp!, {r3, lr}
    BL      sched_select_next
    LDMIA   sp!, {r3, lr}

    /* Load next task's PSP and restore r4-r11 */
    LDR     r1, [r3]	/* r1 = new sched_current_tcb */
    LDR     r0, [r1, #0]    /* r0 = new PSP */

#if defined(__ARM_FP)
    TST     lr, #0x10
    IT      EQ
    VLDMIAEQ r0!, {s16-s31}
#endif

    LDMIA   r0!, {r4-r11}

    MSR     PSP, r0
    ISB

    CPSIE   I
    BX      lr

    .size PendSV_Handler, . - PendSV_Handler


    .global sched_start_first_task
    .type   sched_start_first_task, %function
    .thumb_func
sched_start_first_task:

    LDR     r0, =sched_current_tcb
    LDR     r0, [r0]
    LDR     r0, [r0, #0]    /* TCB.sp */

    ADDS    r0, r0, #32
    MSR     PSP, r0
    ISB

    MOV     r0, #2
    MSR     CONTROL, r0
    ISB

    POP     {r0-r5} /* r0=arg, r5=LR */
    MOV     lr, r5
    POP     {r5}    /* PC */
    POP     {r4}    /* xPSR discard */

    CPSIE   I
    BX      r5

    .size sched_start_first_task, . - sched_start_first_task

#else
#  error "Unsupported ARM architecture - need ARMv6-M or ARMv7-M"
#endif

    .end