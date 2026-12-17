# DMX512 Receiver Library for CCS C (PIC)

A small, generic **DMX512 receiver** for the [CCS C compiler](https://www.ccsinfo.com/),
aimed at **PIC16F1** parts (and any PIC with a hardware EUSART that can run at
250 kbaud).

The library is deliberately **application-agnostic**: it hands your program a
*window* of consecutive DMX channels as raw bytes. What you do with them —
servos, relays, LED dimmers, motor PWM — is up to the main program.

- **Author:** Martin Andersen / [ideaalab](http://www.ideaalab.com)
- **Version:** 0.2 (tested on a PIC16F1825 receiving DMX frames — see [Status](#status))

---

## Features

- **Windowed buffer** — stores only the `DMX_WINDOW` channels this node cares
  about, not all 512, so it fits in a small PIC's RAM (the 4-servo example uses
  ~92 bytes of RAM total).
- **Runtime base address** — set the start channel at run time, e.g. from a DIP
  switch, via `DMXInit(address)`.
- **BREAK detection by framing error** — the standard, clock-agnostic method
  (also used by Microchip's DMX library and Arduino's DMXSerial). No timer is
  needed for reception.
- **Optional fail-safe** — `DMXSignalPresent()` reports loss of signal so you
  can build a safety interlock.
- **Coexists with a servo driver** — uses the EUSART (and one free timer only
  when the fail-safe is enabled). **Timer1 and CCP1 are left untouched**, so it
  runs alongside the [ideaalab servo_library](https://github.com/ideaalab/servo_library).

## How it works

DMX512 is essentially an asynchronous UART stream at **250 kbaud, 8N2**, sent
over **RS-485**. Each packet begins with a **BREAK** (line low ≥ 88 µs) followed
by a start code and up to 512 channel bytes.

The receiver runs a small state machine inside the EUSART RX interrupt:

1. **BREAK** — a byte flagged with a *framing error* marks the start of a packet.
2. **START** — the first byte after the break is the start code (`0x00` for
   standard dimmer data).
3. **DATA** — channels are counted; only those inside
   `[base, base + DMX_WINDOW)` are stored. When the window is complete the
   buffer is committed and the state machine waits for the next break.

Details that matter in practice:

- **Short universes.** Many controllers send fewer than 512 channels. If a
  packet ends before the window is complete (or the window runs past channel
  512), what arrived is committed at the next BREAK, one packet later, and the
  missing channels read as `0`.
- **Slow application.** If the program does not read a frame before the next
  ones arrive, the ring does not overflow: the ISR keeps overwriting its own
  buffer with the newest frame and never touches the one being read. Older
  frames are dropped; `DMXKbhit()` still reports the newest.
- **Errors.** A framing error with data other than `0x00` is noise, and a UART
  overrun means bytes were lost: in both cases the packet is dropped instead of
  delivering channels shifted to the wrong place. This also covers bytes left
  in the UART before `DMXInit()`, so starting the PIC while DMX is already
  flowing is safe.
- **Fail-safe.** Once the signal is lost, `DMXSignalPresent()` stays FALSE
  until the next frame (the 16-bit tick count wraps every 45-67 s, depending on
  the clock; version 0.1 reported a signal again for half a second after about
  66 s without DMX).
- **Timeout in real milliseconds at any clock.** CCS cannot make an exact 1 ms
  tick (it gives 1.024 ms at 8-32 MHz and 0.683 ms at 48 MHz), so the library
  converts `DMX_FAILSAFE_MS` with the real tick rate. Before, the timeout was
  counted in ticks: 512 ms at 32 MHz and 341 ms at 48 MHz for a setting of 500.

## Hardware

- An **RS-485 transceiver** (MAX485, SN75176, ADM485, …) between the DMX line
  and the PIC's `UxRX` pin.
- For a receive-only node, tie the transceiver's `/RE` low (or drive it with
  `DMX_ENABLE`, optional) to keep it always receiving.
- A clock that yields exactly 250 kbaud. Internal 32 MHz on a PIC16F1 works and
  is recommended for CPU headroom.

## Peripheral usage

| Peripheral        | Used by this library                     |
|-------------------|------------------------------------------|
| EUSART (`INT_RDA`)| DMX reception (always)                   |
| One timer         | Fail-safe time base **only if enabled**  (default Timer2) |
| Timer1 / CCP1     | **Never** — reserved for the servo driver|

## Configuration

Define any of these **before** `#include "dmx.c"`:

| Macro             | Default   | Meaning                                                    |
|-------------------|-----------|------------------------------------------------------------|
| `DMX_UART_NUM`    | `1`       | EUSART to use (1–4). Most PIC16F1 have only one.           |
| `DMX_WINDOW`      | `8`       | Number of consecutive channels this node reads.            |
| `DMX_BUFFERS`     | `2`       | Ring buffers (2 or more; 2 = double buffering).            |
| `DMX_FAILSAFE_MS` | `500`     | ms without a valid frame before signal is "lost" (up to 20000). `0` disables the fail-safe (and frees its timer). |
| `DMX_TIMER`       | `2`       | Timer for the fail-safe time base (when enabled).          |
| `DMX_START_CODE`  | `0x00`    | Accepted start code.                                       |
| `DMX_ENABLE`      | *(unset)* | Optional pin driving the transceiver `/RE`.                |

The receive pin is the EUSART's `UxRX` pin; the library does not choose it. On
parts that can move it (`APFCON`), select it in your program. Up to version 0.1
there was a `DMX_RCV` define: it was never used and can be removed from projects.

The library declares the EUSART with `#use rs232(... stream=DMX_STREAM)`. If a
project also prints debug messages through another `#use rs232`, use
`fprintf()` with its own stream: a plain `printf()` goes to the last `#use rs232`
declared, which could be the DMX port at 250 kbaud.

## API

```c
void DMXInit(int16 start_channel);   // start receiving at 'start_channel' (1..512)
int1 DMXKbhit(void);                 // TRUE if a new frame is waiting
void DMXGetd(int8 *dst, int16 count);// copy the window into dst (count bytes)
int1 DMXSignalPresent(void);         // FALSE if the DMX signal was lost (or never arrived)
```

## Quick start

```c
#include <16F1829.h>
#fuses NOWDT, PUT, NOMCLR, NOLVP
#use delay(internal=32MHz)

#define DMX_UART_NUM  1
#define DMX_WINDOW    4
#include "dmx.c"

void main(void)
{
   int8 dmx[DMX_WINDOW];

   DMXInit(1);                 // base address = channel 1
   enable_interrupts(GLOBAL);

   while(TRUE)
   {
      if(DMXKbhit())
         DMXGetd(dmx, DMX_WINDOW);

      // dmx[0..3] now hold channels 1..4
   }
}
```

## Examples

Two ready-to-adapt examples are provided (adjust PIC, fuses, clock and pins to
your board):

- [`examples/leds/leds.c`](examples/leds/leds.c) — **4 dimmable LEDs**, one DMX
  channel per LED, mapped straight onto hardware PWM. No lock, no fail-safe: the
  simplest possible node.
- [`examples/servos/servos.c`](examples/servos/servos.c) — **4 servos** with a
  per-servo safety **lock** channel and fail-safe. A servo moves only when the
  DMX signal is live *and* its lock channel is exactly `255`.
  Requires the [servo_library](https://github.com/ideaalab/servo_library)
  (`servo.c` / `servo.h`) on the include path.

### Address selection

The examples read the base address at runtime so a DIP switch can pick it. A
common scheme is *fixed high bits + a few DIP bits*, with the device occupying
`DMX_WINDOW` channels per step:

```c
address = DMX_BASE_FIXED + (dip_value * DMX_WINDOW);
```

The actual DIP reading (digital pins, or one ADC pin with a resistor ladder) is
left as a placeholder in the examples.

## Status

**v0.2**, tested on a PIC16F1825 at 32 MHz receiving DMX frames generated by a PC
through a USB-UART adapter (250 kbaud 8N2, BREAK of about 1 ms, start code +
512 channels), connected directly at logic level (no RS-485 line):

| Test | Result |
|---|---|
| Base 1, window of 8 | All channels correct, no frames lost, signal present |
| PIC started while DMX is flowing (12 times) | First frame always aligned |
| Base 509 + window of 8 (past channel 512) | Channels 509–512 received, the rest read 0 |
| Base 20, controller sending only 24 channels | Channels 20–24 received, the rest read 0 |
| Application reading every 150 ms (a frame every ~60 ms) | Reads the newest frame every time, never mixed data |
| Fail-safe | FALSE before the first frame, TRUE with DMX, FALSE ~500 ms after it stops and still FALSE 75 s later |

Version 0.1 failed the last four tests: no frames at all with the window past
the end of the universe, `DMXKbhit()` reporting no data when the application
fell behind, the first frame shifted by one channel in 1 of 4 starts, and the
fail-safe reporting a signal before any frame had arrived.

Code size: the fixes add 77 words of ROM and 2 bytes of RAM to version 0.1
(907 -> 984 words for a test program on a PIC16F1825).

Not tested yet: a real RS-485 bus and console, and reception while driving
servos (interrupt load).

## License

Released under the [MIT License](LICENSE). This is an original implementation;
the windowed-buffer receiver concept is common to many DMX slave drivers.
