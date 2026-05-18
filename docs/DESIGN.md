# Design Document - Economical Smart Fan System

Target MCU: **PIC16F84A** &nbsp;|&nbsp; Clock: **4 MHz XT** &nbsp;|&nbsp; Toolchain: **MPASM / gpasm**

---

## 1. System overview

The firmware controls a DC motor (fan) via software PWM. An IR beam-break
sensor on the door pin `RB0/INT` increments a people counter `N`.
The duty cycle is

```
D = N / N_max          (capped at 100 % when N >= N_max)
V_avg = D * Vs
```

A toggle switch (`RB6`) selects:

| MODE | Display | UP / DOWN buttons modify |
|------|---------|--------------------------|
| 0    | `N`     | `N` (manual override of speed) |
| 1    | `N_max` | `N_max` (sensitivity) |

The bonus auto-calibration mode adapts `N_max` automatically, see §6.

---

## 2. Pin assignment

| Pin | Direction | Function |
|-----|-----------|----------|
| RA0..RA3 | OUT | BCD nibble to **74LS47** (BCD-to-7-segment decoder) |
| RA4      | IN  | unused (open-drain) |
| RB0/INT  | IN  | IR sensor, falling edge = entry |
| RB1      | OUT | PWM out -> motor MOSFET gate |
| RB2      | OUT | DIG_UNITS multiplex enable (PNP base) |
| RB3      | OUT | DIG_TENS  multiplex enable (PNP base) |
| RB4      | IN (pull-up) | UP   pushbutton, active low |
| RB5      | IN (pull-up) | DOWN pushbutton, active low |
| RB6      | IN (pull-up) | MODE toggle switch |
| RB7      | OUT | unused (idle 0) |

PORTB pull-ups are enabled via `OPTION_REG.~RBPU = 0`, removing the need for
external pull-up resistors on the buttons and switch.

---

## 3. Timing budget

Timer 0 is the heartbeat. Configuration:

| OPTION_REG bit | Value | Meaning |
|----------------|-------|---------|
| /RBPU          | 0     | enable PORTB pull-ups |
| INTEDG         | 0     | IR sensor: falling edge |
| T0CS           | 0     | TMR0 from instruction clock |
| PSA            | 1     | prescaler -> WDT (so TMR0 is fast) |
| PS2..0         | xxx   | don't care |

With `PSA = 1`, TMR0 increments at `Fosc / 4 = 1 MHz` -> 1 µs/count.
Reloading TMR0 with `156` makes the next overflow happen after
`256 - 156 = 100` counts:

```
T_isr = 100 us            -> ISR rate = 10 kHz
```

### 3.1 PWM frequency

The PWM frame is `N_max` ISR-ticks long. So:

```
f_pwm = 10 kHz / N_max
```

| N_max | f_pwm |
|-------|--------|
| 10    | 1.0 kHz |
| 20    | 500 Hz  |
| 50    | 200 Hz  |
| 99    | ~101 Hz |

All of these are well above the mechanical inductance corner of a small DC
motor and far above the eye's flicker threshold for the LED indicator,
so they are perfectly usable for fan-speed control.

### 3.2 Display refresh

Each digit is enabled for `MUX_PERIOD = 50` ISR-ticks = 5 ms.
Full refresh (units + tens) = 10 ms -> **100 Hz refresh** per digit, no
visible flicker.

### 3.3 Auto-cal window

```
ACAL_WIN = 30000 ticks * 100 us = 3.0 s    (0x7530)
```

---

## 4. PWM math: avoiding division

A naive implementation of `D = N / N_max` requires an 8-bit division every
PWM frame. Division on the PIC16F84A is several tens of instructions and
would consume a significant fraction of every 100 µs ISR.

We avoid division entirely by realising that

```
duty cycle  =  HIGH_ticks / FRAME_ticks
            =  N / N_max     when FRAME_ticks = N_max  and  HIGH_ticks = N
```

So the ISR simply maintains a tick counter `PWM_TICK` modulo `N_max`, and
drives the PWM pin HIGH while `PWM_TICK < eff_N`, where
`eff_N = min(N, N_max)`. The result is **mathematically exact** (no
rounding) and uses only an increment, a subtract-with-borrow, and a clamp.
Total ISR work for the PWM update is **9 instructions**.

Saturation when `N > N_max` is implicit because `eff_N` is clamped, which
naturally caps duty at 100 %.

---

## 5. ALU helpers used

PIC16F84A has no multiply or divide. Two small tricks are used:

| Need | Trick |
|------|-------|
| BCD conversion (0..99) | Repeated subtraction of 10 (`UpdateDigits`) |
| `2 * N`               | `RLF N, W` after `BCF STATUS, C` |
| `N >= K`              | `SUBWF` then test `STATUS,C` |

---

## 6. Bonus: automatic N_max adjustment

Two flag bits are accumulated **inside the ISR** during each 3 s window:

| Flag  | Set when                       |
|-------|--------------------------------|
| A_CAP | `eff_N == N_max` (duty == 100 %) |
| A_HI  | `2*N > N_max`    (duty >= 50 %)  |

At the end of each window the ISR sets `F_ACAL_DUE` so the foreground task
`DoAutoCal` runs. Decision tree:

```
if A_CAP set      ->  N_max++  (saturating at 99), reset low-duty streak
else if A_HI set  ->  reset low-duty streak
else              ->  low-duty streak++
                       if streak == 4   -> N_max-- (floor 1), reset streak
```

Four windows of 3 s = 12 s of "long period" before `N_max` is shrunk.
This is fast enough to feel responsive in a simulation while slow enough
to avoid hunting in real-world use.

---

## 7. Concurrency / shared variables

`NCOUNT` is written by the IR ISR, by the UP button handler, and by the
DOWN button handler. The button handlers wrap the increment/decrement
in a `BCF INTCON, GIE` / `BSF INTCON, GIE` pair so the ISR cannot land
between the read-modify-write.

`ACAL_FLAGS` is set in the ISR and cleared in `DoAutoCal`, but the only
operation in `DoAutoCal` that touches it is a final `clrf` *after* the
decision is taken, and the ISR never sets a flag the foreground was about
to read because they are read-then-cleared. No race exists.

`F_REDRAW` and `F_ACAL_DUE` are single-bit flags set in one place and
cleared in the consuming routine - the standard PIC-style flag handshake.

---

## 8. Memory footprint

| Section         | Words used (approx.) |
|-----------------|----------------------|
| Vectors         | 2 |
| Init (Start)    | 22 |
| Main loop       | 7 |
| UpdateDigits    | 12 |
| PollButtons     | 18 |
| HandleUp/Down   | 22 |
| Debounce        | 8 |
| DoAutoCal       | 22 |
| Isr             | ~70 |
| **Total**       | **~180 / 1024 words** |

Plenty of room remains in the 1 K-word program memory for additional
features the user might add later (e.g. an LCD or a UART-based debug).

RAM usage: 18 bytes out of 68 available in the 0x0C..0x4F GP area.
