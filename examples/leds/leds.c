////////////////////////////////////////////////////////////////////////////////
////                    Example: 4 dimmable LEDs over DMX                    ////
////                                                                          ////
//// Dims 4 LEDs from DMX, one channel per LED. No protection: no lock        ////
//// channel and no fail-safe. This is the simplest possible DMX node -       ////
//// it maps 4 raw DMX bytes straight onto 4 hardware PWM outputs.            ////
////                                                                          ////
//// DMX window layout (4 channels, offsets 0..3 from the base address):      ////
////   offset 0 -> LED 1 brightness (0..255)                                  ////
////   offset 1 -> LED 2 brightness (0..255)                                  ////
////   offset 2 -> LED 3 brightness (0..255)                                  ////
////   offset 3 -> LED 4 brightness (0..255)                                  ////
////                                                                          ////
//// The fail-safe is disabled (DMX_FAILSAFE_MS 0), which also frees Timer2   ////
//// for the PWM time base. On DMX loss the LEDs simply hold their last       ////
//// value.                                                                   ////
////                                                                          ////
//// Adjust the PIC, fuses, clock and pins to match your board.               ////
////////////////////////////////////////////////////////////////////////////////

#include <16F1829.h>
#fuses NOWDT, PUT, NOMCLR, NOLVP
#use delay(internal=32MHz)

/* --------------------------------- DMX ------------------------------------ */
#define DMX_UART_NUM      1                // EUSART #1 (INT_RDA)
#define DMX_RCV           PIN_B5           // UxRX pin (adjust to your board)
#define DMX_WINDOW        4                // one channel per LED
#define DMX_BUFFERS       2
#define DMX_FAILSAFE_MS   0                // no protection -> no fail-safe timer
#include "../../dmx.c"

/* Base address = 6 fixed bits + 4 DIP bits (DIP reading left as placeholder). */
#define DMX_BASE_FIXED    1

int16 ReadDmxAddress(void)
{
   int8 dip = 0;                          // TODO: read the real DIP switch here
   return (DMX_BASE_FIXED + ((int16)dip * DMX_WINDOW));
}

/* --------------------------------- main ----------------------------------- */
void main(void)
{
   int8 dmx[DMX_WINDOW];

   /* PWM time base on Timer2: ~1.95 kHz at 32 MHz, 8-bit resolution. */
   setup_timer_2(T2_DIV_BY_16, 255, 1);
   setup_ccp1(CCP_PWM);                   // LED 1
   setup_ccp2(CCP_PWM);                   // LED 2
   setup_ccp3(CCP_PWM);                   // LED 3
   setup_ccp4(CCP_PWM);                   // LED 4

   memset(dmx, 0, sizeof(dmx));           // start with all LEDs off
   DMXInit( ReadDmxAddress() );           // enable INT_RDA at the DIP address
   enable_interrupts(GLOBAL);             // (no servo lib here, so enable it ourselves)

   while(TRUE)
   {
      if(DMXKbhit())
         DMXGetd(dmx, DMX_WINDOW);        // refresh the window with the latest frame

      /* Map each DMX byte (0..255) straight onto a PWM duty cycle. */
      set_pwm1_duty(dmx[0]);
      set_pwm2_duty(dmx[1]);
      set_pwm3_duty(dmx[2]);
      set_pwm4_duty(dmx[3]);
   }
}
