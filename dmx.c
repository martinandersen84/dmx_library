////////////////////////////////////////////////////////////////////////////////
////                                 dmx.c                                   ////
////                                                                          ////
//// DMX512 receiver implementation. See dmx.h for configuration and the      ////
//// public API description.                                                 ////
////                                                                          ////
//// Typical use:                                                            ////
////     #define DMX_UART_NUM 1                                               ////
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

   disable_interrupts(DMX_INT);
   dmx_rx_mode = DMX_WAIT_BREAK;
   dmx_next_in = dmx_next_out = 0;
   dmx_channel = 0;

#if DMX_FAILSAFE_MS > 0
   dmx_last_tick = get_ticks();
   dmx_got_frame = FALSE;
#endif

   /* Bytes received before now (even with an overrun) are discarded by the
      ISR: it starts in DMX_WAIT_BREAK and drops the frame on OERR. */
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
   int16 last;

   if(!dmx_got_frame)
      return FALSE;

   disable_interrupts(DMX_INT);   // 16-bit value written by the ISR: read it whole
   last = dmx_last_tick;
   enable_interrupts(DMX_INT);

   if((int16)(get_ticks() - last) < DMX_FAILSAFE_TICKS)
      return TRUE;

   /* Lost. Latch it until the next frame: the 16-bit tick count wraps every
      45-67 s (depending on the clock) and the difference would look recent again. */
   dmx_got_frame = FALSE;
   return FALSE;
#else
   return TRUE;
#endif
}

///////////////////////////////////////////////////////////////////////////////
// dmx_commit() - called from the ISR only
//  Hands the window being filled to the application. If the ring is full (the
//  application has not read the previous frames) the index does not advance:
//  the ISR keeps overwriting this same buffer with the newest frame and never
//  touches the one the application may be reading.
///////////////////////////////////////////////////////////////////////////////
void dmx_commit(void)
{
   int8 next;

   next = dmx_next_in + 1;
   if(next >= DMX_BUFFERS)
      next = 0;
   if(next != dmx_next_out)
      dmx_next_in = next;

#if DMX_FAILSAFE_MS > 0
   dmx_last_tick = get_ticks();
   dmx_got_frame = TRUE;
#endif
}

///////////////////////////////////////////////////////////////////////////////
// DMX receive ISR
//  Fires on every received byte. State machine:
//   - BREAK : a 0x00 byte flagged with a FRAMING ERROR marks the start of a
//             frame. If the previous frame ended before completing the window
//             (short universe), what it brought is committed now.
//   - OVERRUN: bytes were lost, the frame is dropped.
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
   int8 i;

   data  = fgetc(DMX_STREAM);   // read the byte (CCS captures status, clears OERR)
   error = RS232_ERRORS;        // UART status right after the read

   /* Lost bytes: the channel count is wrong from here on -> drop the frame.
      This byte is stale too (even if it carries a framing error, it is an old
      BREAK whose frame was lost): wait for the next one. */
   if(error & DMX_OVERRUN_ERROR)
   {
      dmx_rx_mode = DMX_WAIT_BREAK;
      return;
   }

   if(error & DMX_FRAME_ERROR)
   {
      if(data == 0x00)
      {
         /* DMX BREAK. A frame shorter than the window end is committed here. */
         if((dmx_rx_mode == DMX_WAIT_DATA) && (dmx_channel > dmx_start_channel))
            dmx_commit();
         dmx_rx_mode = DMX_WAIT_START;
      }
      else
         dmx_rx_mode = DMX_WAIT_BREAK;   // framing error with data: noise, drop the frame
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
            for(i=0; i<DMX_WINDOW; i++)   // channels the controller does not send read as 0
               dmx_rx_data[dmx_next_in][i] = 0x00;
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
            dmx_commit();
            dmx_rx_mode = DMX_WAIT_BREAK;
         }
         break;
   }
}
