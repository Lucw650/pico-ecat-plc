(* Main file: programs and CONFIGURATION. Function blocks and functions
   are in their own files in fb/ (Blinker, ScaleInt); tools/st_flash.sh
   compiles all .st files in this folder together.

   Test program for the PLC runtime with EtherCAT I/O.
   Every function uses its own input and output, so that a test on the
   hardware can check them separately.

   Inputs                        Outputs
   %IX0.0  pass through          %QX1.0  = %IX0.0
   %IX0.1  start delay           %QX1.1  = TON 1 s
   %IX0.2  count pulse           %QX1.2  = counter >= 5
   %IX0.3  reset counter         %QB0    = whole clock byte %IB93 (%QX0.0..0.7)
                                 %QX3.0  = blinker 1 (Blinker, 500 ms), always on
                                 %QX2.0  = blinker 2 (Blinker, 1 s), always on
                                 %QX1.7  = %IW0 > 5000 (threshold)
   %IW0    analog input (mV)     %QW0    = ScaleInt(%IW0, 2, 5000)
                                 %QW1    = counter value
                                 %QX3.1..3.3 = clock bits .5, .3, .7
                                 %QX1.6  = heartbeat (bit 4 of a counter)
                                 %QX202.3 = GPIO19, 10 Hz (clock bit .0)

   Fits the bus with the EC2-IO16T as first digital module (%IX0..1,
   %QX0..1), an EL2004 after it (%QX2.0), an EL4002 (%QW0..1) and an
   EL3162 (%IW0..1).
*)

PROGRAM main
  VAR_EXTERNAL
    CLOCK : BYTE;        (* clock byte %IB93, see VAR_GLOBAL in the CONFIGURATION *)
    LOC_LED : BOOL;      (* GPIO19, see VAR_GLOBAL in the CONFIGURATION *)
  END_VAR
  VAR
    di_pass    AT %IX0.0 : BOOL;
    di_start   AT %IX0.1 : BOOL;
    di_pulse   AT %IX0.2 : BOOL;
    di_reset   AT %IX0.3 : BOOL;
    ai_in      AT %IW0   : INT;

    do_pass    AT %QX1.0 : BOOL;
    do_delay   AT %QX1.1 : BOOL;
    do_counter AT %QX1.2 : BOOL;
    do_blink   AT %QX3.0 : BOOL;
    do_blink2  AT %QX2.0 : BOOL;
    do_thresh  AT %QX1.7 : BOOL;
    ao_out     AT %QW0   : INT;
    ao_counter AT %QW1   : INT;
    do_clk1hz  AT %QX3.1 : BOOL;
    do_clk2hz  AT %QX3.2 : BOOL;
    do_clk05   AT %QX3.3 : BOOL;
    do_clock   AT %QB0   : BYTE;   (* %QX0.0..%QX0.7 = DO0..DO7 EC2-IO16T *)

    t_delay : TON;
    blink1  : Blinker;   (* fb/blinker.st *)
    blink2  : Blinker;
    pulses  : CTU;
  END_VAR

  (* 1. pass through *)
  do_pass := di_pass;

  (* 2. switch-on delay *)
  t_delay(IN := di_start, PT := T#1s);
  do_delay := t_delay.Q;

  (* 3. counter on the rising edge (CTU detects the edge itself) *)
  pulses(CU := di_pulse, R := di_reset, PV := 5);
  do_counter := pulses.Q;
  ao_counter := pulses.CV;

  (* 4. blinking lights: 2 instances of the same function block *)
  blink1(enable := TRUE, period := T#500ms);
  do_blink := blink1.q;
  blink2(enable := TRUE, period := T#1s);
  do_blink2 := blink2.q;

  (* 5. analog *)
  ao_out := ScaleInt(ai_in, 2, 5000);   (* fb/scale.st *)
  do_thresh := ai_in > 5000;

  (* 6. clock byte: bits of %IB93 directly to outputs *)
  do_clk1hz := CLOCK.5;   (* 1 Hz *)
  do_clk2hz := CLOCK.3;   (* 2 Hz *)
  do_clk05  := CLOCK.7;   (* 0.5 Hz *)
  do_clock  := CLOCK;     (* whole clock byte to %QB0 *)

  (* 7. local pin GPIO19 blinks at 10 Hz *)
  LOC_LED    := CLOCK.0;
END_PROGRAM

PROGRAM heartbeat
  VAR
    do_heart AT %QX1.6 : BOOL;
    cnt : DINT;
  END_VAR
  cnt := cnt + 1;
  do_heart := cnt.4;
END_PROGRAM

CONFIGURATION CONFIG0
  VAR_GLOBAL
    (* Clock byte, filled by the firmware, 50 % on/off:
       bit .0 10 Hz, .1 5 Hz, .2 2.5 Hz, .3 2 Hz, .4 1.25 Hz, .5 1 Hz,
       .6 0.625 Hz, .7 0.5 Hz. Use it with VAR_EXTERNAL CLOCK : BYTE. *)
    CLOCK AT %IB93 : BYTE;

    (* Local GPIO of the W55RP20 *)
    LOC_LED AT %QX202.3 : BOOL;   (* GPIO19 *)
  END_VAR
  RESOURCE RES0 ON PLC
    TASK FAST(INTERVAL := T#10ms, PRIORITY := 1);
    TASK SLOW(INTERVAL := T#10ms, PRIORITY := 2);
    PROGRAM INST_IO WITH FAST : main;
    PROGRAM INST_HEART WITH SLOW : heartbeat;
  END_RESOURCE
END_CONFIGURATION
