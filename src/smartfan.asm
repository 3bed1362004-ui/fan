;==============================================================================
; smartfan.asm - Economical Smart Fan System on PIC16F84A
;------------------------------------------------------------------------------
; Target  : PIC16F84A,   Fosc = 4 MHz crystal,   Tcy = 1 us
; Toolset : MPASMWIN (MPLAB IDE) or gpasm
;------------------------------------------------------------------------------
; FUNCTIONAL DESCRIPTION
;
;   The system controls the speed of a DC motor (the fan) by software PWM.
;   An IR sensor on RB0/INT increments NCOUNT each time a person enters the
;   room.  The fan duty cycle is D = NCOUNT / NMAX (capped at 100 %).
;
;   A toggle switch (RB6) selects what the two-digit, multiplexed seven-
;   segment display shows and what the UP/DOWN pushbuttons modify:
;
;       MODE = 0   ->   display = NCOUNT,  buttons modify NCOUNT
;                       (manual override of current speed)
;
;       MODE = 1   ->   display = NMAX,    buttons modify NMAX
;                       (sensitivity adjustment)
;
;   BONUS - automatic NMAX adjustment ("smart sensitivity")
;       Every 3 seconds the firmware looks at recorded duty-cycle behaviour:
;         * if duty hit 100 % at any point in the window, NMAX is incremented
;           (saturating at 99)
;         * if duty stayed below 50 % for four consecutive windows (12 s),
;           NMAX is decremented (with a floor of 1)
;
;------------------------------------------------------------------------------
; HARDWARE INTERFACE
;
;   PORTA bit 0..3  : BCD0..BCD3  -> 74LS47 BCD-to-7-segment decoder
;                                    (multiplexed between the two digits)
;   PORTA bit 4     : unused (open-drain pin, left as input)
;
;   PORTB bit 0     : IR sensor input (RB0/INT, falling edge = entry)
;   PORTB bit 1     : PWM output to motor driver MOSFET gate
;   PORTB bit 2     : DIG_UNITS enable (drives PNP base of units digit)
;   PORTB bit 3     : DIG_TENS  enable (drives PNP base of tens  digit)
;   PORTB bit 4     : UP   pushbutton (active low, internal pull-up)
;   PORTB bit 5     : DOWN pushbutton (active low, internal pull-up)
;   PORTB bit 6     : MODE toggle switch (0 = N, 1 = NMAX)
;   PORTB bit 7     : unused
;
;------------------------------------------------------------------------------
; PROGRAM STRUCTURE
;
;   0x0000  reset vector  -> goto Start
;   0x0004  ISR vector    -> goto Isr  (handles RB0/INT and TMR0 overflow)
;   Start                 init TRIS, OPTION_REG, RAM, INTCON, TMR0
;   Main                  forever: AutoCal, UpdateDigits, PollButtons
;   Isr                   IR-edge handler + 100 us PWM/display/AutoCal tick
;   subroutines           UpdateDigits, PollButtons, HandleUp, HandleDown,
;                         DoAutoCal, Debounce
;
;==============================================================================

        list      p=16F84A, r=dec
        #include  <p16f84a.inc>

        errorlevel -302         ; suppress bank-warning for known-Bank-0 writes

        __CONFIG  _CP_OFF & _WDT_OFF & _PWRTE_ON & _XT_OSC

;==============================================================================
; Pin-symbol macros (pinned for readability; resolved by MPASM #define)
;==============================================================================

#define IR_PIN          PORTB,0
#define PWM_PIN         PORTB,1
#define DIG_UNITS       PORTB,2
#define DIG_TENS        PORTB,3
#define BTN_UP          PORTB,4
#define BTN_DN          PORTB,5
#define MODE_SW         PORTB,6

;==============================================================================
; Compile-time constants
;==============================================================================

MAX_PEOPLE      equ     d'99'   ; saturation cap for NCOUNT and NMAX
MIN_NMAX        equ     d'1'    ; floor for NMAX
DEF_NMAX        equ     d'10'   ; power-on default NMAX

; ---------- TMR0 timing -------------------------------------------------------
; OPTION_REG is configured with PSA = 1 so the prescaler is assigned to the
; WDT.  TMR0 then increments at Fosc/4 = 1 MHz (one count per us).  Reloading
; with 156 makes the next overflow occur after 256 - 156 = 100 counts = 100 us.
; That gives an ISR rate of 10 kHz.  Each PWM frame is NMAX ISR-ticks long,
; so PWM frequency ranges from 10 kHz/NMAX, i.e. ~101 Hz at NMAX=99 to
; 10 kHz at NMAX=1.
TMR0_RELOAD     equ     d'156'

; ---------- Display multiplex -------------------------------------------------
; Switch active digit every 50 ISR ticks = 5 ms.  Each digit is therefore
; refreshed at 100 Hz (well above the 50 Hz flicker threshold).
MUX_PERIOD      equ     d'50'

; ---------- Auto-calibration window ------------------------------------------
; 30000 ISR-ticks * 100 us = 3.0 s   (0x7530 = 30000)
ACAL_WIN_LO     equ     0x30
ACAL_WIN_HI     equ     0x75

; Number of consecutive low-duty windows before NMAX is decremented.
; 4 windows * 3 s = 12 s of "long period" of low usage.
LOW_DUTY_THRES  equ     d'4'

; Approximate button debounce length (~30 ms at 1 us/cycle).
DEBOUNCE_OUTER  equ     d'120'

;==============================================================================
; RAM allocation (PIC16F84A general-purpose RAM is 0x0C..0x4F, Bank 0)
;==============================================================================

        cblock  0x0C
                W_TEMP          ; ISR W save
                S_TEMP          ; ISR STATUS save
                NCOUNT          ; people count, 0..MAX_PEOPLE
                NMAX            ; sensitivity, MIN_NMAX..MAX_PEOPLE
                PWM_TICK        ; current tick within PWM frame
                MUX_TICK        ; ISR tick counter for digit multiplex
                MUX_DIGIT       ; 0 = units active, 1 = tens active
                UNITS           ; BCD units digit (0..9)
                TENS            ; BCD tens  digit (0..9)
                ACAL_L          ; auto-cal window timer low  byte
                ACAL_H          ; auto-cal window timer high byte
                ACAL_FLAGS      ; bit0=A_CAP : duty was 100 % some time
                                ; bit1=A_HI  : duty was >= 50 % some time
                LOW_DUTY_CNT    ; consecutive low-duty windows
                FLAGS           ; bit0=F_REDRAW   bit1=F_ACAL_DUE
                BTN_PREV        ; previous PORTB sample (UP/DN/MODE bits)
                TMP             ; general scratch
                D1              ; delay scratch 1
                D2              ; delay scratch 2
        endc

F_REDRAW        equ     0
F_ACAL_DUE      equ     1
A_CAP           equ     0
A_HI            equ     1

;==============================================================================
; Reset / interrupt vectors
;==============================================================================

        org     0x0000
        goto    Start

        org     0x0004
        goto    Isr

;==============================================================================
; Start - one-time initialization at power-on / reset
;
;   Inputs : none
;   Output : - TRIS registers configured
;            - OPTION_REG configured (pull-ups on, INT falling, TMR0 fast)
;            - All RAM variables initialized
;            - INTCON enabled (GIE | T0IE | INTE)
;==============================================================================
Start:
        ; ----- Bank 1: configure TRIS and OPTION_REG -----
        bsf     STATUS, RP0

        ; TRISB: 1 = input, 0 = output
        ;        bit:  76543210
        ;              ||||||||-- RB0  IR sensor             (input)
        ;              |||||||--- RB1  PWM out               (output)
        ;              ||||||---- RB2  DIG_UNITS enable      (output)
        ;              |||||----- RB3  DIG_TENS  enable      (output)
        ;              ||||------ RB4  UP button             (input)
        ;              |||------- RB5  DOWN button           (input)
        ;              ||-------- RB6  MODE switch           (input)
        ;              |--------- RB7  unused                (output, idle 0)
        movlw   b'01110001'
        movwf   TRISB

        ; TRISA: only RA4 is left as input (open-drain, unused).
        movlw   b'00010000'
        movwf   TRISA

        ; OPTION_REG :
        ;   bit 7  /RBPU  = 0  -> enable PORTB internal pull-ups
        ;   bit 6  INTEDG = 0  -> RB0/INT triggers on falling edge
        ;   bit 5  T0CS   = 0  -> TMR0 from internal instruction clock
        ;   bit 4  T0SE   = 0  -> ignored when T0CS = 0
        ;   bit 3  PSA    = 1  -> prescaler -> WDT (TMR0 runs at Fosc/4)
        ;   bit 2-0 PS    = 000  (don't care since PSA = 1)
        movlw   b'00001000'
        movwf   OPTION_REG

        bcf     STATUS, RP0     ; back to Bank 0

        ; ----- Initial port states -----
        clrf    PORTA
        clrf    PORTB

        ; ----- Initial RAM state -----
        clrf    NCOUNT
        movlw   DEF_NMAX
        movwf   NMAX

        clrf    PWM_TICK
        clrf    MUX_TICK
        clrf    MUX_DIGIT
        clrf    UNITS
        clrf    TENS
        clrf    ACAL_FLAGS
        clrf    LOW_DUTY_CNT
        clrf    FLAGS
        clrf    BTN_PREV

        movlw   ACAL_WIN_LO
        movwf   ACAL_L
        movlw   ACAL_WIN_HI
        movwf   ACAL_H

        bsf     FLAGS, F_REDRAW         ; force first BCD computation

        ; ----- Preload TMR0 and enable interrupts -----
        movlw   TMR0_RELOAD
        movwf   TMR0

        ; INTCON :  GIE = 1, T0IE = 1, INTE = 1
        movlw   b'10110000'
        movwf   INTCON
        ; fall through to Main

;==============================================================================
; Main - background loop
;
;   - process auto-cal window if expired
;   - recompute BCD digits when needed
;   - poll buttons (edge-triggered, with debounce)
;==============================================================================
Main:
        btfsc   FLAGS, F_ACAL_DUE
        call    DoAutoCal

        btfsc   FLAGS, F_REDRAW
        call    UpdateDigits

        call    PollButtons
        goto    Main

;==============================================================================
; UpdateDigits - convert displayed value to BCD digits.
;
;   Source value  : if MODE = 0 -> NCOUNT   (current speed indicator)
;                   if MODE = 1 -> NMAX     (sensitivity)
;   Algorithm     : repeated subtraction of 10 (no division required)
;   Inputs        : NCOUNT or NMAX
;   Outputs       : TENS, UNITS (each 0..9)
;   Side effects  : clears F_REDRAW, uses TMP
;==============================================================================
UpdateDigits:
        bcf     FLAGS, F_REDRAW

        movf    NCOUNT, W
        btfsc   MODE_SW
        movf    NMAX, W
        movwf   TMP                     ; TMP = value to display (0..99)

        clrf    TENS
ud_loop:
        movlw   d'10'
        subwf   TMP, W                  ; W = TMP - 10
        btfss   STATUS, C               ; C=0 -> TMP < 10, done
        goto    ud_done
        movwf   TMP
        incf    TENS, F
        goto    ud_loop
ud_done:
        movf    TMP, W
        movwf   UNITS
        return

;==============================================================================
; PollButtons - sample UP/DOWN/MODE on PORTB and react to edges.
;
;   Detected events:
;     * MODE bit changed       -> trigger redraw
;     * UP   pressed (1 -> 0)  -> HandleUp
;     * DOWN pressed (1 -> 0)  -> HandleDown
;
;   A blocking debounce delay is run only when an UP/DOWN edge actually
;   fires, so the main loop normally completes very quickly.
;
;   Inputs        : PORTB[6:4], BTN_PREV
;   Outputs       : may modify NCOUNT, NMAX, FLAGS
;   Scratch       : TMP, D1, D2
;==============================================================================
PollButtons:
        movf    PORTB, W
        andlw   b'01110000'             ; isolate UP, DOWN, MODE
        movwf   TMP                     ; TMP = current sample

        ; ----- detect MODE change (any toggle of bit 6) -----
        movf    BTN_PREV, W
        xorwf   TMP, W                  ; W = bits that changed
        movwf   D2                      ; save change-mask for MODE check
        btfsc   D2, 6
        bsf     FLAGS, F_REDRAW

        ; ----- detect UP/DOWN press edges (1 -> 0) -----
        comf    TMP, W                  ; W = ~current  (1 where pressed)
        andwf   BTN_PREV, W             ; W = newly-pressed mask
        andlw   b'00110000'
        movwf   D1                      ; D1 = press edges

        ; update previous sample
        movf    TMP, W
        movwf   BTN_PREV

        ; dispatch UP
        btfsc   D1, 4
        call    HandleUp
        ; dispatch DOWN
        btfsc   D1, 5
        call    HandleDown

        ; debounce only if a press was processed
        movf    D1, F
        btfss   STATUS, Z
        call    Debounce
        return

;------------------------------------------------------------------------------
; HandleUp - UP-button action depending on MODE.
;   MODE = 0  : NCOUNT++   (saturated at MAX_PEOPLE).  Critical section
;               with GIE off because the IR ISR also writes NCOUNT.
;   MODE = 1  : NMAX++     (saturated at MAX_PEOPLE)
;------------------------------------------------------------------------------
HandleUp:
        btfsc   MODE_SW
        goto    hu_nmax
        ; ---- modify NCOUNT ----
        movlw   MAX_PEOPLE
        subwf   NCOUNT, W               ; W = NCOUNT - MAX
        btfsc   STATUS, C               ; C=1 means NCOUNT >= MAX
        return
        bcf     INTCON, GIE
        incf    NCOUNT, F
        bsf     INTCON, GIE
        bsf     FLAGS, F_REDRAW
        return
hu_nmax:
        ; ---- modify NMAX ----
        movlw   MAX_PEOPLE
        subwf   NMAX, W
        btfsc   STATUS, C
        return
        incf    NMAX, F
        bsf     FLAGS, F_REDRAW
        return

;------------------------------------------------------------------------------
; HandleDown - DOWN-button action depending on MODE.
;   MODE = 0  : NCOUNT-- (floor 0)
;   MODE = 1  : NMAX--   (floor MIN_NMAX)
;------------------------------------------------------------------------------
HandleDown:
        btfsc   MODE_SW
        goto    hd_nmax
        ; ---- NCOUNT-- but not below 0 ----
        movf    NCOUNT, F
        btfsc   STATUS, Z
        return
        bcf     INTCON, GIE
        decf    NCOUNT, F
        bsf     INTCON, GIE
        bsf     FLAGS, F_REDRAW
        return
hd_nmax:
        ; ---- NMAX-- but not below MIN_NMAX ----
        movf    NMAX, W
        sublw   MIN_NMAX                ; W = MIN - NMAX, C=1 if MIN >= NMAX
        btfsc   STATUS, C
        return                          ; already at floor
        decf    NMAX, F
        bsf     FLAGS, F_REDRAW
        return

;------------------------------------------------------------------------------
; Debounce - ~30 ms blocking delay
;
;   Outer loop : DEBOUNCE_OUTER iterations
;   Inner loop : 250 NOP-cycles  (~250 us each iteration)
;   Total      : ~250 * 120 = 30 000 us
;
;   ISR keeps running during this delay - PWM and display are unaffected.
;------------------------------------------------------------------------------
Debounce:
        movlw   DEBOUNCE_OUTER
        movwf   D2
db_o:
        movlw   d'250'
        movwf   D1
db_i:
        nop
        decfsz  D1, F
        goto    db_i
        decfsz  D2, F
        goto    db_o
        return

;==============================================================================
; DoAutoCal - bonus auto-calibration of NMAX.
;
;   Called from Main once per 3-second window (when ISR has set F_ACAL_DUE).
;   Reads ACAL_FLAGS to learn what duty levels were observed during the
;   window, adjusts NMAX accordingly, and clears the window flags.
;
;   Rules:
;     * if duty hit 100 % at any tick during the window  -> NMAX++
;       (and reset the low-duty streak)
;     * else if duty exceeded 50 % at any tick           -> reset streak
;     * else                                              -> streak++
;       and if streak == LOW_DUTY_THRES, NMAX-- (floor MIN_NMAX), reset
;==============================================================================
DoAutoCal:
        bcf     FLAGS, F_ACAL_DUE

        btfss   ACAL_FLAGS, A_CAP
        goto    ac_no_cap
        ; --- saturated this window: bump NMAX ---
        clrf    LOW_DUTY_CNT
        movlw   MAX_PEOPLE
        subwf   NMAX, W
        btfsc   STATUS, C               ; NMAX already at MAX
        goto    ac_clr
        incf    NMAX, F
        bsf     FLAGS, F_REDRAW
        goto    ac_clr

ac_no_cap:
        btfss   ACAL_FLAGS, A_HI
        goto    ac_low
        ; high duty seen -> reset streak
        clrf    LOW_DUTY_CNT
        goto    ac_clr

ac_low:
        incf    LOW_DUTY_CNT, F
        movf    LOW_DUTY_CNT, W
        sublw   LOW_DUTY_THRES          ; W = THRES - cnt, Z=1 when equal
        btfss   STATUS, Z
        goto    ac_clr
        ; --- streak hit threshold: shrink NMAX ---
        clrf    LOW_DUTY_CNT
        movf    NMAX, W
        sublw   MIN_NMAX                ; W = MIN - NMAX, C=1 if NMAX <= MIN
        btfsc   STATUS, C
        goto    ac_clr
        decf    NMAX, F
        bsf     FLAGS, F_REDRAW

ac_clr:
        clrf    ACAL_FLAGS
        return

;==============================================================================
; Isr - interrupt service routine
;
;   Sources handled:
;     INTF (RB0/INT) : IR sensor edge -> NCOUNT++ (saturating)
;     T0IF (TMR0)    : 100 us tick -> PWM update, display multiplex,
;                      auto-cal flag tracking, window countdown
;
;   Context: W and STATUS are saved using the standard swap-trick so that
;   none of the four ALU flags are disturbed.
;==============================================================================
Isr:
        movwf   W_TEMP
        swapf   STATUS, W
        movwf   S_TEMP
        bcf     STATUS, RP0             ; ensure Bank 0

        ;======================================================================
        ; IR sensor handler  (RB0/INT, falling edge)
        ;======================================================================
        btfss   INTCON, INTF
        goto    isr_chk_t0
        bcf     INTCON, INTF

        ; saturating NCOUNT++
        movlw   MAX_PEOPLE
        subwf   NCOUNT, W
        btfsc   STATUS, C               ; NCOUNT >= MAX -> skip
        goto    isr_chk_t0
        incf    NCOUNT, F
        bsf     FLAGS, F_REDRAW

isr_chk_t0:
        btfss   INTCON, T0IF
        goto    isr_exit
        bcf     INTCON, T0IF
        movlw   TMR0_RELOAD
        movwf   TMR0

        ;======================================================================
        ; eff_N = min(NCOUNT, NMAX)   (clamp - no division needed)
        ; The C flag of this compare is reused to update A_CAP.
        ;======================================================================
        movf    NMAX, W
        subwf   NCOUNT, W               ; W = NCOUNT - NMAX, C=1 iff N>=NMAX
        movf    NCOUNT, W               ; default eff_N
        btfsc   STATUS, C               ; if N >= NMAX...
        movf    NMAX, W                 ;   ...use NMAX instead
        movwf   TMP                     ; TMP = eff_N

        btfsc   STATUS, C               ; cap reached this tick?
        bsf     ACAL_FLAGS, A_CAP       ;   yes: record saturation

        ;======================================================================
        ; PWM compare on current PWM_TICK:  HIGH while PWM_TICK < eff_N
        ;
        ; PWM_TICK takes the values 0,1,...,NMAX-1, so HIGH for exactly eff_N
        ; ticks out of NMAX -> duty = eff_N / NMAX, exact.
        ;======================================================================
        movf    TMP, W
        subwf   PWM_TICK, W             ; W = PWM_TICK - eff_N
        btfss   STATUS, C               ; C=0 -> PWM_TICK < eff_N -> HIGH
        goto    pwm_high
        bcf     PWM_PIN
        goto    pwm_done
pwm_high:
        bsf     PWM_PIN
pwm_done:

        ;======================================================================
        ; Advance PWM_TICK with wrap (next-tick value).
        ;======================================================================
        incf    PWM_TICK, F
        movf    NMAX, W
        subwf   PWM_TICK, W             ; W = PWM_TICK - NMAX
        btfsc   STATUS, C               ; PWM_TICK >= NMAX -> wrap to 0
        clrf    PWM_TICK

        ;======================================================================
        ; High-duty (>= 50 %) flag  : true iff 2*NCOUNT > NMAX
        ;======================================================================
        bcf     STATUS, C
        rlf     NCOUNT, W               ; W = 2*NCOUNT  (no overflow, N<=99)
        subwf   NMAX, W                 ; W = NMAX - 2*NCOUNT
        btfss   STATUS, C               ; C=0 -> 2N > NMAX -> high duty
        bsf     ACAL_FLAGS, A_HI

        ;======================================================================
        ; Display multiplex
        ;======================================================================
        incf    MUX_TICK, F
        movlw   MUX_PERIOD
        subwf   MUX_TICK, W             ; W = MUX_TICK - PERIOD
        btfss   STATUS, C
        goto    isr_acal
        clrf    MUX_TICK

        ; Blank both digits to suppress ghosting during data transition
        bcf     DIG_UNITS
        bcf     DIG_TENS

        ; Toggle which digit is active
        movlw   1
        xorwf   MUX_DIGIT, F
        btfsc   MUX_DIGIT, 0
        goto    mux_tens

        ; --- show units ---
        movf    UNITS, W
        andlw   0x0F
        movwf   PORTA                   ; BCD on RA0..RA3
        bsf     DIG_UNITS
        goto    isr_acal

mux_tens:
        ; --- show tens ---
        movf    TENS, W
        andlw   0x0F
        movwf   PORTA
        bsf     DIG_TENS

        ;======================================================================
        ; Auto-cal 16-bit window countdown
        ;======================================================================
isr_acal:
        movlw   1
        subwf   ACAL_L, F               ; ACAL_L--
        btfss   STATUS, C               ; borrow?
        decf    ACAL_H, F               ;   propagate borrow into ACAL_H

        ; reached zero?
        movf    ACAL_L, W
        iorwf   ACAL_H, W
        btfss   STATUS, Z
        goto    isr_exit

        ; reload window and signal Main
        movlw   ACAL_WIN_LO
        movwf   ACAL_L
        movlw   ACAL_WIN_HI
        movwf   ACAL_H
        bsf     FLAGS, F_ACAL_DUE

isr_exit:
        swapf   S_TEMP, W
        movwf   STATUS                  ; restore Z, C, DC, RP0
        swapf   W_TEMP, F               ; swap-back trick preserves Z
        swapf   W_TEMP, W
        retfie

;==============================================================================
        end
;==============================================================================
