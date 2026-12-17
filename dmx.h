////////////////////////////////////////////////////////////////////////////////
////                                 dmx.h                                   ////
////                                                                          ////
//// DMX512 receiver library for the CCS C compiler, targeting PIC16F1 (and   ////
//// any PIC with a hardware EUSART able to run at 250 kbaud).                ////
////                                                                          ////
//// The library is GENERIC: it hands the application a WINDOW of DMX_WINDOW  ////
//// consecutive channels starting at a runtime-selectable base address. It  ////
//// knows nothing about what is connected downstream (servos, relays, LEDs, ////
//// PWM dimmers, ...); the main program interprets the received bytes.       ////
////                                                                          ////
//// Highlights                                                              ////
////   - Base address selected at RUNTIME (e.g. from a DIP switch).           ////
////   - BREAK detected via UART framing error (no timer, clock-agnostic).    ////
////   - Windowed buffer: only DMX_WINDOW bytes are stored, not all 512, so   ////
////     it fits comfortably in a small PIC's RAM.                            ////
////   - Optional fail-safe (loss-of-signal detection) for safety inter-      ////
////     locks.                                                              ////
////                                                                          ////
//// Peripherals used                                                        ////
////   - One hardware EUSART (INT_RDA / INT_RDA2 / ...).                      ////
////   - One free timer, ONLY if the fail-safe is enabled (see DMX_FAILSAFE). ////
////   Timer1 and CCP1 are intentionally left untouched so this library can   ////
////   coexist with a Timer1+CCP1 based servo driver.                        ////
////                                                                          ////
//// Author: Martin Andersen / ideaalab (http://www.ideaalab.com)            ////
//// License: MIT (see LICENSE). Original implementation; the windowed-buffer ////
//// receiver concept is common to many DMX slave drivers.                    ////
////////////////////////////////////////////////////////////////////////////////

#ifndef _DMX_H
#define _DMX_H

#include <stdint.h>

#ifndef TRUE
 #define TRUE   1
#endif
#ifndef FALSE
 #define FALSE  0
#endif

#define DMX_MAX_CHANNELS   512

/* ---------------------------------------------------------------------------
 * Configuration
 * Override any of these with a #define in your main file BEFORE #include "dmx.c"
 * ------------------------------------------------------------------------- */

#ifndef DMX_UART_NUM
 #define DMX_UART_NUM     1           // EUSART number to use (1..4). Most
#endif                                // PIC16F1 parts have only one -> leave 1.

#ifndef DMX_WINDOW
 #define DMX_WINDOW       8           // number of consecutive channels this node reads
#endif

#ifndef DMX_BUFFERS
 #define DMX_BUFFERS      2           // ring buffers (2 = double buffering)
#endif
#if DMX_BUFFERS < 2
 #error "DMX_BUFFERS must be 2 or more (one buffer is always being filled by the ISR)"
#endif

#ifndef DMX_FAILSAFE_MS
 #define DMX_FAILSAFE_MS  500         // ms without a valid frame before the signal
#endif                                // is considered lost (0 = disable fail-safe)
#if DMX_FAILSAFE_MS > 20000
 #error "DMX_FAILSAFE_MS must be 20000 or less (the 16-bit tick count must not wrap)"
#endif

#ifndef DMX_START_CODE
 #define DMX_START_CODE   0x00        // accepted start code (0x00 = standard dimmer data)
#endif

/* ---------------------------------------------------------------------------
 * Derived UART / interrupt selection.
 * NUMERIC comparison is used on purpose: the interrupt tokens (INT_RDA, ...)
 * are NOT constants that CCS can evaluate inside a #if expression.
 * ------------------------------------------------------------------------- */
#if DMX_UART_NUM == 1
 #define DMX_UART UART1
 #define DMX_INT  INT_RDA
#elif DMX_UART_NUM == 2
 #define DMX_UART UART2
 #define DMX_INT  INT_RDA2
#elif DMX_UART_NUM == 3
 #define DMX_UART UART3
 #define DMX_INT  INT_RDA3
#elif DMX_UART_NUM == 4
 #define DMX_UART UART4
 #define DMX_INT  INT_RDA4
#else
 #error "DMX_UART_NUM must be 1, 2, 3 or 4"
#endif

/* Hardware UART for DMX: 250 kbaud, 8 data bits, no parity, 2 stop bits (8N2).
 * ERRORS lets the compiler auto-clear OERR (so the UART never latches up) and
 * exposes the UART status in RS232_ERRORS, where the framing-error bit flags
 * the DMX BREAK. */
#use rs232(DMX_UART, BAUD=250000, BITS=8, PARITY=N, STOP=2, ERRORS, stream=DMX_STREAM)

/* Framing-error bit mask inside RS232_ERRORS (RCSTA<2> = FERR).
 * NOTE: if your CCS version names the error variable differently, adjust here
 * (check the generated .lst). */
#define DMX_FRAME_ERROR   0x04
/* Overrun bit (RCSTA<1> = OERR): bytes were lost, so the channel count of the
 * current frame can no longer be trusted. */
#define DMX_OVERRUN_ERROR 0x02

/* Timer used only for the fail-safe time base (when DMX_FAILSAFE_MS > 0).
 * CCS derives the timer setup from the system clock, so this stays portable
 * across clock frequencies. */
#if DMX_FAILSAFE_MS > 0
 #ifndef DMX_TIMER
  #define DMX_TIMER       2           // a free timer (servos use Timer1 + CCP1)
 #endif
 #use timer(TIMER=DMX_TIMER, TICK=1ms, BITS=16, ISR)
 /* CCS picks the nearest tick it can make, not exactly 1 ms (1.024 ms at
    8-32 MHz, 0.683 ms at 48 MHz): convert the timeout with the real tick rate
    (TICKS_PER_SECOND comes from #use timer). */
 #define DMX_FAILSAFE_TICKS ((int16)(((int32)DMX_FAILSAFE_MS * TICKS_PER_SECOND + 500) / 1000))
#endif

/* Receiver state machine phases. */
typedef enum { DMX_WAIT_BREAK, DMX_WAIT_START, DMX_WAIT_DATA } dmx_rx_mode_t;

/* ---------------------------------------------------------------------------
 * Global state (CCS single-translation-unit convention: defined in the header)
 * ------------------------------------------------------------------------- */
int16          dmx_start_channel;                     // base address (runtime)
int8           dmx_rx_data[DMX_BUFFERS][DMX_WINDOW];  // ring of received windows
int8           dmx_next_in;                           // buffer the ISR is filling
int8           dmx_next_out;                          // buffer the app reads next
int16          dmx_channel;                           // current channel counter
dmx_rx_mode_t  dmx_rx_mode;                           // receiver state
#if DMX_FAILSAFE_MS > 0
int16          dmx_last_tick;                         // timestamp of last full frame
int1           dmx_got_frame;                         // a frame has arrived since DMXInit()
#endif

/* ---------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------- */

/* Start receiving. 'start_channel' is the first DMX channel of the window
 * (1..512), typically read from a DIP switch. GLOBAL interrupts must be
 * enabled separately in main(). */
void DMXInit(int16 start_channel);

/* TRUE when the ISR has completed a new frame the application has not read yet. */
int1 DMXKbhit(void);

/* Copy the oldest unread window into 'dst' ('count' bytes). If count > DMX_WINDOW
 * the extra bytes are zero-filled. Advances the ring buffer.
 * Channels of the window that the controller did not send (short universe, or a
 * window running past channel 512) read as 0. If the application falls behind,
 * frames are dropped but the newest one is kept: it is delivered as soon as a
 * buffer is free. */
void DMXGetd(int8 *dst, int16 count);

/* FALSE when no valid frame has arrived for more than DMX_FAILSAFE_MS, and
 * also before the first frame after DMXInit().
 * Always TRUE when the fail-safe is disabled (DMX_FAILSAFE_MS == 0).
 * Use it as a safety interlock: no signal -> do not drive actuators. */
int1 DMXSignalPresent(void);

#endif  /* _DMX_H */
