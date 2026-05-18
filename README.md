# Economical Smart Fan System (PIC16F84A)

An MPLAB/Proteus project that controls a DC-motor fan whose RPM scales
linearly with the number of people in the room, sensed by an IR
beam-break sensor. The firmware fits in well under 1 K words and is
written entirely in PIC assembly, as required by the brief.

```
D = N / N_max    (capped at 100 %)        V_avg = D * Vs
```

Two pushbuttons and a toggle switch let the user override the current
speed (`N`) or the sensitivity (`N_max`); a bonus auto-calibration mode
adapts `N_max` automatically based on observed duty cycle.

---

## Repository layout

```
fan/
├── README.md             this file - quick-start
├── src/
│   └── smartfan.asm      complete firmware (MPASM / gpasm)
└── docs/
    ├── DESIGN.md         system design, timing budgets, calculations
    └── SCHEMATIC.md      Proteus build sheet (components, wiring)
```

---

## Hardware in one picture

```
                                    +5V
                                     |
              +--------- 10k --------+--- /MCLR
              |
              |   +-------------+
   IR ---->RB0|   |             |RA0..RA3 ---> 74LS47 ---> 7-seg(x2)
   PWM <-- RB1|   |  PIC16F84A  |RB2,RB3   --> digit-mux drivers
   UP  ---  RB4|   |   4 MHz    |
   DOWN -  RB5|   |             |
   MODE -  RB6|   |             |
              |   +-------------+
              |
              +-- crystal + 22pF caps on OSC1/OSC2
```

See `docs/SCHEMATIC.md` for the full build sheet.

---

## How it works

* **TMR0 ISR @ 10 kHz** drives a Bresenham-style software PWM whose duty
  is exactly `N / N_max` - no division needed.
* **RB0/INT** triggers on the falling edge of the IR sensor and
  increments `N` (saturating at 99).
* **Display** is a 2-digit, multiplexed common-cathode 7-seg fed by a
  74LS47 BCD decoder; refresh rate is 100 Hz per digit.
* **Auto-cal** monitors duty-cycle saturation/under-use over 3-second
  windows and nudges `N_max` accordingly.

Full timing analysis, PWM-frequency table, and the rationale for every
design choice are in `docs/DESIGN.md`.

---

## Building

### MPLAB IDE (Windows)

1. `Project -> New Project... -> Standalone Project`
2. Device: **PIC16F84A**, Toolchain: **MPASM**
3. Add `src/smartfan.asm` to *Source Files*.
4. Build. Output: `smartfan.hex`.

### Command line (gpasm, Linux/Mac)

```bash
gpasm -p p16f84a -o smartfan.hex src/smartfan.asm
```

---

## Simulating in Proteus

1. Build the schematic per `docs/SCHEMATIC.md`.
2. Double-click the PIC, set:
   * Program File: `smartfan.hex`
   * Processor Clock: `4 MHz`
3. Run the simulation. Sanity checks:
   * Both digits read `00`. Toggle MODE to high - they read `10`.
   * Click the IR `LOGICSTATE` to fire pulses; `N` increments.
   * Open the **Digital Oscilloscope** on RB1 - the duty cycle equals
     `N / N_max`.

---

## Bonus feature

`N_max` self-tunes:

| Observation over 3 s window  | Action                       |
|------------------------------|------------------------------|
| Duty hit 100 %               | `N_max++` (cap 99)           |
| Duty stayed below 50 % for 4 windows (12 s) | `N_max--` (floor 1) |
| Anything else                | hold steady                  |

It is fully self-contained in the ISR (flag-collection) and `DoAutoCal`
(decision); no extra hardware required.
