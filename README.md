# DMX512 Receiver Library for CCS C (PIC)

A small, generic **DMX512 receiver** for the [CCS C compiler](https://www.ccsinfo.com/),
aimed at **PIC16F1** parts (and any PIC with a hardware EUSART that can run at
250 kbaud).

The library is deliberately **application-agnostic**: it hands your program a
*window* of consecutive DMX channels as raw bytes. What you do with them —
servos, relays, LED dimmers, motor PWM — is up to the main program.

- **Author:** Martin Andersen / [ideaalab](http://www.ideaalab.com)
- **Version:** 0.1 (compiles clean; **not yet validated on real DMX hardware** — see [Status](#status))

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
| `DMX_RCV`         | `PIN_C7`  | `UxRX` pin (transceiver `RO`).                             |
| `DMX_WINDOW`      | `8`       | Number of consecutive channels this node reads.            |
| `DMX_BUFFERS`     | `2`       | Ring buffers (2 = double buffering).                       |
| `DMX_FAILSAFE_MS` | `500`     | ms without a valid frame before signal is "lost". `0` disables the fail-safe (and frees its timer). |
| `DMX_TIMER`       | `2`       | Timer for the fail-safe time base (when enabled).          |
| `DMX_START_CODE`  | `0x00`    | Accepted start code.                                       |
| `DMX_ENABLE`      | *(unset)* | Optional pin driving the transceiver `/RE`.                |

## API

```c
void DMXInit(int16 start_channel);   // start receiving at 'start_channel' (1..512)
int1 DMXKbhit(void);                 // TRUE if a new frame is waiting
void DMXGetd(int8 *dst, int16 count);// copy the window into dst (count bytes)
int1 DMXSignalPresent(void);         // FALSE if the DMX signal was lost
```

## Quick start

```c
#include <16F1829.h>
#fuses NOWDT, PUT, NOMCLR, NOLVP
#use delay(internal=32MHz)

#define DMX_UART_NUM  1
#define DMX_RCV       PIN_B5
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

This is **v0.1**. Both the library and the examples **compile cleanly** with CCS
targeting a PIC16F1829 at 32 MHz, but the code has **not yet been validated on a
real DMX bus**. Before relying on it, verify on hardware:

- that framing-error BREAK detection behaves as expected on your part, and that
  `RS232_ERRORS & 0x04` really flags the break (the error-variable name can vary
  between CCS versions — check the generated `.lst`);
- OERR recovery under load (e.g. while also driving servos);
- the start-code / channel-1 alignment (possible off-by-one).

Feedback and hardware reports are welcome.

## License

Released under the [MIT License](LICENSE). This is an original implementation;
the windowed-buffer receiver concept is common to many DMX slave drivers.
