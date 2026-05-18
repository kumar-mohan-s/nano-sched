/*
 * system.c  -- Standalone SAMC21J18A clock initialisation
 *
 * -----------------------------------------------------------------------------
 * THE SAMC21 CLOCK SYSTEM -- CONCEPTUAL OVERVIEW
 *
 *  Think of the clock system as a pipeline with three stages:
 *
 *  |---------------|     |-------------------|     |-----------------|
 *  |  Oscillator   |-----|  Clock Generator  |-----|  Peripheral CLK |
 *  |  (source)     |     |  (GCLK GENn)      |     |  (what runs)    |
 *  |---------------|     |-------------------|     |-----------------|
 *
 *  Stage 1 - Oscillators (sources of raw clock signal):
 *    OSC48M   : 48 MHz internal RC.  ENABLED at reset, but divided by 12
 *               outputs 4 MHz.  Factory-calibrated; no external component.
 *    OSCULP32K: 32 kHz ultra-low-power RC (always on, used for WDT/RTC).
 *    XOSC     : External crystal (up to 32 MHz).  Not used here.
 *    XOSC32K  : External 32.768 kHz crystal.  Not used here.
 *
 *  Stage 2 - Generic Clock Generators (GCLKs 0-8):
 *    GCLK0 is the "main clock", it feeds the CPU and most peripherals.
 *    At reset: GCLK0 source = OSC48M, internal divider = 12 / 4 MHz CPU.
 *    Goal    : GCLK0 source = OSC48M, internal divider =  1 / 48 MHz CPU.
 *
 *  Stage 3 - Peripheral clocks:
 *    Each peripheral picks which GCLK feeds it via GCLK_PCHCTRL registers.
 *    SysTick is special , it uses the CPU clock directly (no GCLK route).
 *
 * -----------------------------------------------------------------------------
 * NVM WAIT STATES - WHY THIS IS STEP 1
 *
 *  Flash memory (NVM) has a fixed read access time: ~30 ns on SAMC21.
 *
 *  CPU clock period at 48 MHz = 1/48e6 = 20.8 ns.
 *  Flash read time             = 30 ns.
 *
 *  If the CPU issues a flash read at 48 MHz it comes back for the result
 *  after 20.8 ns , but the flash hasn't finished (30 ns).  WRONG DATA.
 *
 *  "Wait states" tell the CPU to stall N extra cycles before reading:
 *    0 wait states: CPU stalls 0 extra cycles , works  ~24 MHz
 *    1 wait state : CPU stalls 1 extra cycle  2  - 20.8 = 41.6 ns works - 48 MHz
 *
 *  YOU MUST SET WAIT STATES BEFORE INCREASING THE CLOCK - if you switch to
 *  48 MHz first and set wait states second, the CPU will execute instructions
 *  fetched from flash with wrong data in between and behaviour is undefined.
 *
 *  Register: NVMCTRL_CTRLB bits [4:1] (RWS field, 4 bits wide)
 *  Value 1 = 1 wait state.
 *
 * -----------------------------------------------------------------------------
 * OSC48M - THE INTERNAL 48 MHz OSCILLATOR
 *
 *  OSCCTRL_OSC48MCTRL register (8-bit, offset 0x14 in OSCCTRL block):
 *    bit 7 ONDEMAND : 1 = oscillator runs only when a peripheral needs it.
 *                     0 = oscillator always runs.  We use 0 (always-on).
 *    bit 1 ENABLE   : 1 = oscillator is enabled.  Already 1 at reset.
 *
 *  OSCCTRL_OSC48MDIV register (8-bit, offset 0x15):
 *    bits [3:0] DIV : output = 48 / (DIV + 1).
 *    Reset value = 11 = 48 / 12 = 4 MHz.
 *    We write 0  = 48 /  1 = 48 MHz.
 *
 *  After writing OSC48MDIV, the hardware needs time to re-lock the oscillator.
 *  We poll OSCCTRL_OSC48MSYNCBUSY.OSC48MDIV until it clears (write sync done).
 *  Then we poll OSCCTRL_STATUS.OSC48MRDY until it sets (oscillator stable).
 *
 * -----------------------------------------------------------------------------
 * GCLK0 - MAIN CLOCK GENERATOR
 *
 *  GCLK_GENCTRL[0] (32-bit, one register per generator):
 *    bits [2:0] SRC  : clock source.  6 = OSC48M.  Already 6 at reset.
 *    bit     8  GENEN: generator enable.  1 = on.   Already 1 at reset.
 *    bits[24:16] DIV : output divider.  0 or 1 pass-through (no division).
 *
 *  Because GCLK registers are synchronised across clock domains, writes need
 *  a handshake.  We poll GCLK_SYNCBUSY.GENCTRL0 until it clears.
 *
 * -----------------------------------------------------------------------------
 */
#include <xc.h>              /* device registers via -mprocessor=ATSAMC21J18A */
#include "system.h"

/*
 * SystemCoreClock the CMSIS standard global variable that records the
 * current CPU frequency in Hz.  Other code (including sched_init) reads
 * this to configure SysTick correctly.
 *
 * We initialise it to the reset default (4 MHz) and update it after the
 * clock switch.
 */
uint32_t SystemCoreClock = 4000000UL; /* 48 MHz / 12 = 4 MHz at reset */

void SystemCoreClockUpdate(void) {}   /* stub call clock_init_48mhz instead */

/*
 * clock_init_48mhz switch SAMC21J18A from 4 MHz reset clock to 48 MHz.
 *
 * Call this at the very top of main(), before anything else.
 *
 * Execution time: ~10 �s worst case (OSC48M stabilisation).
 */
void clock_init_48mhz(void)
{
    /* Step 1: NVM wait states
     *
     * MUST happen before clock speed increases.
     *
     * NVMCTRL is at 0x41004000 (see samc21j18a.h: NVMCTRL_REGS macro).
     * NVMCTRL_CTRLB is the control B register at offset 0x04.
     * RWS field is bits [4:1].  We preserve other bits with read-modify-write.
     *
     * NVMCTRL_CTRLB_RWS(1) expands to: (1 << 1) & 0x1E = 0x02.
     * Writing 1 to RWS = 1 wait state inserted on every NVM read.            */
    NVMCTRL_REGS->NVMCTRL_CTRLB = (NVMCTRL_REGS->NVMCTRL_CTRLB & ~NVMCTRL_CTRLB_RWS_Msk)
        | NVMCTRL_CTRLB_RWS(1);

    /* Step 2: Disable OSC48M on-demand mode
     *
     * ONDEMAND=1 (reset default) means the oscillator idles when no
     * peripheral is using it.  Clear it so it runs unconditionally while
     * we reconfigure it prevents it from gating off mid-sequence.
     *
     * OSCCTRL is at 0x40001000 (OSCCTRL_REGS macro).
     * OSC48MCTRL is an 8-bit register at offset 0x14.
     * ~OSCCTRL_OSC48MCTRL_ONDEMAND_Msk clears bit 7.                         */
    OSCCTRL_REGS->OSCCTRL_OSC48MCTRL &= (uint8_t)(~OSCCTRL_OSC48MCTRL_ONDEMAND_Msk);

    /* Step 3: Set OSC48M divider to 1 (full 48 MHz output)
     *
     * OSC48MDIV is an 8-bit register at offset 0x15.
     * DIV=0 output = 48 / (0+1) = 48 MHz.
     *
     * Writing this register starts a synchronisation handshake across the
     * clock domain boundary between the OSC48M block (running on its own
     * ring oscillator) and the APB bus (running on whatever GCLK0 is now).   */
    OSCCTRL_REGS->OSCCTRL_OSC48MDIV = OSCCTRL_OSC48MDIV_DIV(0);

    /* Step 4: Wait for OSC48MDIV write to synchronise
     *
     * OSC48MSYNCBUSY is a 32-bit read-only register at offset 0x18.
     * Bit 2 (OSC48MDIV) is 1 while the new divider value is being
     * propagated into the oscillator's clock domain.
     *
     * Failing to wait here and jumping straight to polling OSC48MRDY can
     * give a false-ready if OSC48MRDY was already set from the previous
     * 4 MHz state.                                                           */
    while (OSCCTRL_REGS->OSCCTRL_OSC48MSYNCBUSY & OSCCTRL_OSC48MSYNCBUSY_OSC48MDIV_Msk)
    {
    
    }

    /* Step 5: Wait for OSC48M to be stable at the new frequency
     *
     * OSCCTRL_STATUS is a 32-bit read-only register at offset 0x0C.
     * Bit 4 (OSC48MRDY) goes high when the oscillator has locked and
     * the output is stable at the requested frequency.
     *
     * At room temperature this typically takes < 10                          */
    while (!(OSCCTRL_REGS->OSCCTRL_STATUS & OSCCTRL_STATUS_OSC48MRDY_Msk))
    {
    
    }

    /* Step 6: Switch GCLK0 to OSC48M with no division
     *
     * GCLK_REGS is at 0x40001C00 (GCLK_REGS macro).
     * GCLK_GENCTRL is an array of 32-bit registers, one per generator.
     * GCLK_GENCTRL[0] is GCLK generator 0 the main CPU clock.
     *
     * We write the full register (not read-modify-write) because all fields
     * must be consistent when GENEN transitions.
     *
     * GCLK_GENCTRL_SRC_OSC48M  = 0x6 in bits [2:0]
     * GCLK_GENCTRL_GENEN_Msk   = bit 8  = generator enable
     * GCLK_GENCTRL_DIV(1)      = 1 in bits [24:16] divide by 1 (passthrough)
     *
     * At reset GCLK0 already uses OSC48M.  Rewriting with DIV=1 ensures
     * the GCLK internal divider also passes the full 48 MHz.                 */
    GCLK_REGS->GCLK_GENCTRL[0] = GCLK_GENCTRL_SRC_OSC48M
                                | GCLK_GENCTRL_GENEN_Msk
                                | GCLK_GENCTRL_DIV(1);

    /* Step 7: Wait for GCLK0 write to synchronise
     *
     * GCLK_SYNCBUSY is at offset 0x04 in the GCLK block.
     * Bit 2 (GENCTRL0) is 1 while GCLK_GENCTRL[0] is being synchronised
     * to the generator's clock domain.
     *
     * From this point the CPU runs at 48 MHz.  The wait loop itself runs
     * at the transitioning frequency that's safe because we already set
     * the NVM wait states in Step 1.                                         */

    while (GCLK_REGS->GCLK_SYNCBUSY & GCLK_SYNCBUSY_GENCTRL0_Msk)
    {
    
    }

    /* Step 8: Update the CMSIS global
     *
     * Other subsystems (SysTick config, delay loops) read SystemCoreClock
     * to know the CPU speed.  Update it now that the switch is complete.     */
    SystemCoreClock = 48000000UL;
}