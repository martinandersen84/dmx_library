////////////////////////////////////////////////////////////////////////////////
////                                 dmx.c                                   ////
////                                                                          ////
//// DMX512 receiver implementation. See dmx.h for configuration and the      ////
//// public API description.                                                 ////
////                                                                          ////
//// Typical use:                                                            ////
////     #define DMX_UART_NUM 1                                               ////
////     #define DMX_RCV      PIN_B5                                          ////
////     #define DMX_WINDOW   8                                               ////
////     #include "dmx.c"                                                     ////
////     ...                                                                  ////
////     DMXInit( address_from_dip );                                         ////
////     enable_interrupts(GLOBAL);                                           ////
////     if(DMXKbhit()) DMXGetd(buffer, DMX_WINDOW);                          ////
////////////////////////////////////////////////////////////////////////////////

#include "dmx.h"

///////////////////////////////////////////////////////////////////////////////
// DMXInit()
//  Sets the base address, resets the receiver state and enables the RX
//  interrupt. GLOBAL interrupts must still be enabled in main().
//   Parameter: start_channel - first DMX channel of the window (1..512).
///////////////////////////////////////////////////////////////////////////////
void DMXInit(int16 start_channel)
{
#ifdef DMX_ENABLE
   output_low(DMX_ENABLE);   // hold RS-485 /RE low -> continuous receive
#endif

   if(start_channel < 1)                start_channel = 1;
   if(start_channel > DMX_MAX_CHANNELS) start_channel = DMX_MAX_CHANNELS;
   dmx_start_channel = start_channel;

   dmx_rx_mode = DMX_WAIT_BREAK;
   dmx_next_in = dmx_next_out = 0;
   dmx_channel = 0;

#if DMX_FAILSAFE_MS > 0
   dmx_last_tick = get_ticks();
#endif

   enable_interrupts(DMX_INT);
}

///////////////////////////////////////////////////////////////////////////////
// DMXKbhit()
//  Returns TRUE if the ISR has completed a frame that main() has not read yet.
///////////////////////////////////////////////////////////////////////////////
int1 DMXKbhit(void)
{
   return (dmx_next_in != dmx_next_out);
}

///////////////////////////////////////////////////////////////////////////////
// DMXGetd()
//  Copies the oldest unread window into 'dst'.
//   Parameters: dst   - destination array
//               count - number of bytes to copy (zero-filled beyond DMX_WINDOW)
///////////////////////////////////////////////////////////////////////////////
void DMXGetd(int8 *dst, int16 count)
{
   int16 i;

   for(i=0; i<count && i<DMX_WINDOW; i++)
      dst[i] = dmx_rx_data[dmx_next_out][i];

   for(; i<count; i++)          // pad if caller asked for more than DMX_WINDOW
      dst[i] = 0x00;

   if(++dmx_next_out >= DMX_BUFFERS)
      dmx_next_out = 0;
}

///////////////////////////////////////////////////////////////////////////////
// DMXSignalPresent()
//  Returns FALSE if more than DMX_FAILSAFE_MS elapsed without a valid frame.
//  Use as a safety interlock (no DMX -> do not move actuators).
///////////////////////////////////////////////////////////////////////////////
int1 DMXSignalPresent(void)
{
#if DMX_FAILSAFE_MS > 0
   return ((int16)(get_ticks() - dmx_last_tick) < DMX_FAILSAFE_MS);
#else
   return TRUE;
#endif
}

///////////////////////////////////////////////////////////////////////////////
// DMX receive ISR
//  Fires on every received byte. State machine:
//   - BREAK : a byte flagged with a FRAMING ERROR marks the start of a frame.
//   - START : the first byte after the break is the START CODE (slot 0).
//   - DATA  : count channels; store only those inside the window
//             [base, base + DMX_WINDOW).
///////////////////////////////////////////////////////////////////////////////
#if DMX_UART_NUM == 1
#INT_RDA
#elif DMX_UART_NUM == 2
#INT_RDA2
#elif DMX_UART_NUM == 3
#INT_RDA3
#elif DMX_UART_NUM == 4
#INT_RDA4
#endif
void dmx_rx_isr(void)
{
   int8 data;
   int8 error;

   data  = fgetc(DMX_STREAM);   // read the byte (CCS captures status, clears OERR)
   error = RS232_ERRORS;        // UART status right after the read

   /* A framing error means the DMX BREAK -> begin a new frame. */
   if(error & DMX_FRAME_ERROR)
   {
      dmx_rx_mode = DMX_WAIT_START;
      return;
   }

   switch(dmx_rx_mode)
   {
      case DMX_WAIT_BREAK:
         /* Idle: waiting for the break, ignore stray bytes. */
         break;

      case DMX_WAIT_START:
         if(data == DMX_START_CODE)
         {
            dmx_channel = 1;              // next byte will be channel 1
            dmx_rx_mode = DMX_WAIT_DATA;
         }
         else
            dmx_rx_mode = DMX_WAIT_BREAK; // unsupported start code -> drop frame
         break;

      case DMX_WAIT_DATA:
         if( (dmx_channel >= dmx_start_channel) &&
             (dmx_channel <  (dmx_start_channel + DMX_WINDOW)) )
         {
            dmx_rx_data[dmx_next_in][dmx_channel - dmx_start_channel] = data;
         }

         dmx_channel++;

         /* Whole window received: commit the buffer and wait for the next
            break (no need to keep counting the remaining channels). */
         if(dmx_channel >= (dmx_start_channel + DMX_WINDOW))
         {
         #if DMX_FAILSAFE_MS > 0
            dmx_last_tick = get_ticks();
         #endif
            if(++dmx_next_in >= DMX_BUFFERS)
               dmx_next_in = 0;
            dmx_rx_mode = DMX_WAIT_BREAK;
         }
         break;
   }
}
