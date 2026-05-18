# Proteus Schematic Description

This document is a build sheet for the Proteus circuit. Construct it
exactly as described below; the firmware in `src/smartfan.asm` is written
against this exact pin map.

---

## 1. Component list (Proteus library names)

| Ref | Library part            | Description |
|-----|-------------------------|-------------|
| U1  | `PIC16F84A`             | Microcontroller |
| U2  | `74LS47`                | BCD-to-7-seg decoder (active-low outputs) |
| X1  | `CRYSTAL`               | 4 MHz crystal |
| C1, C2 | `CAP` 22 pF          | Crystal load |
| C3  | `CAP` 100 nF            | Vdd decoupling |
| R1  | `RES` 10 k              | /MCLR pull-up |
| RN1 | 7 x `RES` 220 R         | Segment current limiters |
| Q1, Q2 | `2N3906` (PNP)       | Common-anode digit drivers |
| RB1, RB2 | `RES` 4.7 k         | Q1/Q2 base resistors |
| DSP1, DSP2 | `7SEG-COM-ANODE` | Common-anode 7-seg digits |
| Q3  | `IRF540` (or `2N7000`)  | Low-side N-MOSFET for the motor |
| RG  | `RES` 220 R             | Gate resistor |
| RGS | `RES` 100 k             | Gate-to-source pull-down |
| D1  | `1N4007`                | Motor flyback diode |
| M1  | `MOTOR-DC`              | The fan motor |
| SW1, SW2 | `BUTTON`            | UP, DOWN pushbuttons |
| SW3 | `SW-SPDT`               | MODE toggle |
| IR1 | `LOGICSTATE` (or `DIPSWC`) | IR-sensor stimulus (active low pulses) |
| OSC1| `OSCILLOSCOPE`          | Proteus virtual scope |

> The IR sensor is *simulated* by a Proteus `LOGICSTATE` toggle (or a
> `DPATTERN` generator) producing a brief logic-low pulse per "person".
> This matches the project requirement to "use a stimulus to simulate the
> behaviour of the IR sensors".

---

## 2. Wiring

### 2.1 PIC core

```
VDD (pin 14)  ->  +5 V       (with C3 100 nF to GND right at the pin)
VSS (pin  5)  ->  GND
OSC1 (pin 16) -+- X1 -+-  C1 22 pF to GND
OSC2 (pin 15) -+      +-  C2 22 pF to GND
/MCLR (pin 4) ->  +5 V via R1 10 k
```

### 2.2 Display (multiplexed, common anode)

```
RA0 -> 74LS47.A
RA1 -> 74LS47.B
RA2 -> 74LS47.C
RA3 -> 74LS47.D
74LS47./LT  -> +5 V
74LS47./BI  -> +5 V
74LS47./RBI -> +5 V

74LS47 outputs a..g  ->  220 R each  ->  segment a..g of BOTH digits in parallel
                                          (this is standard multiplex wiring)

Common anode of DSP1 (units) <- collector of Q1 (PNP)
Common anode of DSP2 (tens)  <- collector of Q2 (PNP)
Emitters of Q1 and Q2  ->  +5 V
Base of Q1  <- 4.7 k <- RB2  (DIG_UNITS)
Base of Q2  <- 4.7 k <- RB3  (DIG_TENS)
```

When `RBn` is logic 1 the PNP is OFF (digit dark); when `RBn` is logic 0
the PNP is ON (digit bright). The firmware uses `bsf` to enable a digit,
so invert one of: either swap PNP for NPN with common-cathode displays, or
add an inverter, **or** simply replace `bsf DIG_*` / `bcf DIG_*` in
firmware with the opposite. The supplied firmware drives `bsf` to enable;
the simplest way to match this is to use **common-cathode** displays with
an NPN low-side driver, like:

```
Common cathode of DSP1 -> collector of Q1 (NPN, e.g. 2N3904)
Emitter of Q1          -> GND
Base of Q1             <- 4.7 k <- RB2  (DIG_UNITS, active high)
```

74LS47 drives common-anode displays; for common cathode swap to a 74LS48
(or use the discrete-inverter approach). Either choice works - just be
consistent throughout the schematic.

### 2.3 IR sensor stimulus

```
IR1 (LOGICSTATE)  -> RB0/INT (pin 6)
```

In Proteus: `RIGHT-CLICK -> Edit Properties` on the `LOGICSTATE`, set its
state to logic 1 (idle high). To simulate "a person passes", click it to
toggle low, then click it again to return to high. Each falling edge
fires the `INT` interrupt and increments `N`.

(Optionally, drive RB0/INT from a `DPATTERN` digital generator to produce
periodic pulses for stress testing.)

### 2.4 Buttons and toggle

```
SW1 (UP)    : RB4 -> SW1 -> GND
SW2 (DOWN)  : RB5 -> SW2 -> GND
SW3 (MODE)  : RB6 -> SW3 -> GND  (the other terminal connects to +5V via
                                  the internal pull-up)
```

PIC internal pull-ups are enabled in firmware (`/RBPU = 0`), so no
external pull-up resistors are needed. All three switches are active low.

### 2.5 PWM and motor

```
RB1 -> 220 R -> Gate of Q3 (IRF540)
Source of Q3 -> GND
Drain of Q3  -> negative terminal of M1
+ terminal of M1 -> +12 V (Vs)        ; or +5 V if simulating with a
                                         small motor
Diode D1 (1N4007): cathode to +12 V, anode to drain of Q3
Pull-down RGS (100 k) from gate to source so the motor stays off if the
PIC is in reset.
```

### 2.6 Oscilloscope

Connect channel A of `OSCILLOSCOPE` to **RB1** and channel B to the **drain
of Q3** (motor side). Set the timebase to 200 µs/div for a clear PWM
trace.

---

## 3. Verifying in simulation

1. Start the simulation. Both displays should show `00` (mode 0, count 0).
2. Toggle SW3 (MODE) high - displays now show `10` (default `N_max = 10`).
3. Toggle SW3 back to MODE = 0. Click the IR `LOGICSTATE` low-then-high
   five times. The display should read `05`. The scope shows a
   1 kHz PWM whose duty cycle is 50 %.
4. Press UP rapidly to walk `N` up to 10. Duty cycle hits 100 %.
   Continue triggering IR pulses (or pressing UP) - `N` saturates at the
   2-digit cap of 99, and after 3 seconds you should see `N_max`
   (visible by toggling SW3 high) increment by one.
5. Press DOWN to walk `N` back to 0. After ~12 s of low duty, `N_max`
   begins to decrement automatically.
