////////////////////////////////////////////////////////////////////////////////
////                        Example: 4 servos over DMX                       ////
////                                                                          ////
//// Drives 4 servos from DMX with a per-servo safety "lock" channel.        ////
////                                                                          ////
//// DMX window layout (8 channels, offsets 0..7 from the base address):      ////
////   offset 0..3 -> LOCK for each servo   (255 = allow motion, else hold)   ////
////   offset 4..7 -> POSITION for each servo (0..255 -> min..max)           ////
////                                                                          ////
//// A servo only moves when there is a valid DMX signal AND its lock channel ////
//// is exactly 255. This gives a fail-safe interlock: lose the signal (or    ////
//// drop the lock) and the servos stop moving.                              ////
////                                                                          ////
//// Dependencies                                                            ////
////   - dmx.c / dmx.h        (this library)                                  ////
////   - servo.c / servo.h    (ideaalab/servo_library) placed next to this    ////
////                          file or on the include path.                   ////
////                                                                          ////
//// Adjust the PIC, fuses, clock and pins to match your board.               ////
////////////////////////////////////////////////////////////////////////////////

#include <16F1829.h>
#device ADC=8
#fuses NOWDT, PUT, NOMCLR, NOLVP
#use delay(internal=32MHz)

/* ------------------------------ Servo driver ------------------------------ */
#define NUM_SERVOS        4
#define SERVO1_PIN        PIN_C0
#define SERVO2_PIN        PIN_C1
#define SERVO3_PIN        PIN_C2
#define SERVO4_PIN        PIN_C3
#define SERVO_INDIRECT_POSITION            // speed-ramped motion (smooths DMX steps)
#define SERVO_POS_MIN     500              // pulse width in us at one end
#define SERVO_POS_MAX     2508             // tuned for Pot_Small mapping (see servo lib)
#include "servo.c"

/* --------------------------------- DMX ------------------------------------ */
#define DMX_UART_NUM      1                // EUSART #1 (INT_RDA)
#define DMX_RCV           PIN_B5           // UxRX pin (adjust to your board)
#define DMX_WINDOW        8                // 4 lock + 4 position channels
#define DMX_BUFFERS       2
#define DMX_FAILSAFE_MS   500              // stop moving if no DMX for 500 ms
#include "../../dmx.c"

/* --------------------------- DMX window layout ---------------------------- */
#define CH_LOCK(n)        (n)              // offsets 0..3 -> lock for servo n
#define CH_POS(n)         (4 + (n))        // offsets 4..7 -> position for servo n
#define DMX_UNLOCK        255             // exact value that enables motion

/* Base address = 6 fixed bits + 4 DIP bits. The actual DIP reading is left as
 * a placeholder (4 digital pins, or 1 ADC pin with a resistor ladder). */
#define DMX_BASE_FIXED    1

int16 ReadDmxAddress(void)
{
   int8 dip = 0;                          // TODO: read the real DIP switch here
   return (DMX_BASE_FIXED + ((int16)dip * DMX_WINDOW));
}

/* --------------------------------- main ----------------------------------- */
void main(void)
{
   int8  dmx[DMX_WINDOW];
   int8  i;

   /* Configure the 4 servos: speed index 0..7, EnergySave on. */
   for(i=0; i<NUM_SERVOS; i++)
      Servo_Config(i, SERVO_POS_MIN, SERVO_POS_MAX, 5, TRUE);

   Servo_init();                          // starts Timer1 + CCP1 and enables GLOBAL

   memset(dmx, 0, sizeof(dmx));           // start locked (lock != 255)
   DMXInit( ReadDmxAddress() );           // enable INT_RDA at the DIP address

   while(TRUE)
   {
      if(DMXKbhit())
         DMXGetd(dmx, DMX_WINDOW);        // refresh the window with the latest frame

      for(i=0; i<NUM_SERVOS; i++)
      {
         /* Safety interlock: move only with a live signal AND the lock
            channel at its exact unlock value. */
         if( DMXSignalPresent() && (dmx[CH_LOCK(i)] == DMX_UNLOCK) )
            Servo_Mover_Pot_Small(i, dmx[CH_POS(i)]);   // DMX byte (0-255) -> position
         else
            Servo_Active(i, FALSE);                      // no permission -> stop driving
      }

      Servo_Refresh_Pos();                // advance the position ramp
   }
}
