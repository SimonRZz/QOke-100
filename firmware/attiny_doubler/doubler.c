/* ATtiny1614 as a 10 -> 20 MHz frequency doubler for the OCXO reference.
 *
 * CCL LUT0 = IN1 XOR IN2, asynchronous (no filter, no edge detector, no clock):
 *   PA1 (pin 11) = OCXO via 1k/2.2k divider (direct)
 *   PA2 (pin 12) = same node via 220 R, 33 pF to GND (~20-25 ns later)
 *   PA4 (pin 2)  = output: a pulse at every OCXO edge -> 20 MHz -> 33 R -> Si5351C CLKIN
 * The rising output edges come from the direct path only (both OCXO edges);
 * the RC delay only sets the pulse width. PA0 (pin 10) stays UPDI.
 * The CPU only sets the LUT up and then sleeps (idle, 32 kHz clock); the logic runs without it.
 *
 * build: make   flash: make flash   (SerialUPDI: FT232 TX-4k7-UPDI, RX direct to UPDI)
 */
#include <avr/io.h>
#include <avr/sleep.h>
#include <avr/xmega.h>

int main(void)
{
    // Main clock from the 32 kHz ULP oscillator: OSC20M stops. Its harmonics
    // (37 x ~19.99 MHz = 739.5 MHz) fell into the QO-100 IF as a drifting hump.
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);                          // no prescaler
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLA, CLKCTRL_CLKSEL_OSCULP32K_gc);
    while (CLKCTRL.MCLKSTATUS & CLKCTRL_SOSC_bm) {}                  // switch done
    PORTA.DIRSET = PIN4_bm;                                 // LUT0 output
    PORTA.PIN1CTRL = 0;                                     // inputs: no pull-up
    PORTA.PIN2CTRL = 0;
    CCL.LUT0CTRLB = CCL_INSEL0_MASK_gc | CCL_INSEL1_IO_gc;  // IN0 masked, IN1 = PA1
    CCL.LUT0CTRLC = CCL_INSEL2_IO_gc;                       // IN2 = PA2
    CCL.TRUTH0 = 0x14;                                      // out = IN1 ^ IN2 (rows 2 and 4)
    CCL.LUT0CTRLA = CCL_OUTEN_bm | CCL_ENABLE_bm;           // async, output on PA4
    CCL.CTRLA = CCL_ENABLE_bm;                              // async LUT: needs no clock
    set_sleep_mode(SLEEP_MODE_IDLE);
    sleep_enable();
    for (;;) sleep_cpu();
}
