(* Shuttle with a CiA 402 drive (Alias ID 1 on the EtherCAT bus): continuously between
   POS_A and POS_B, with ETC_AxisDS402 (etc_axis.st, guard on core 1) and the function
   blocks of the library plcopen-softmotion (MC_Power, MC_Home, MC_MoveAbsolute,
   MC_Reset). See docs/how_it_works.txt, 13.

   LOOK OUT: NO INPUTS, THE MOTOR STARTS BY ITSELF a few seconds after the bus is up,
   also after every power-up of the board. Stop: 's' in the USB console (quick stop,
   drive off) or the emergency stop / STO of the drive. Start again: 'x' (restart).
   This is no safety function.

   At every start the present position becomes 0 (MC_Home, method 35, no motion), then
   the motor moves to POS_B. LOOK OUT: after a restart halfway, 0 is at that place, so
   the shuttle shifts: keep the travel free from there in the plus direction.
   A fault, a lost bus or a drive that switches off: stop and stay off, until 'x'.
   Only a fault that is already there at the start is reset, once.

   With ETC_AxisDS402 the firmware does not write the settings of the drive. This
   program does it before switching on (step 5, SDO): gear, quick stop, windows and
   homing method. Not accepted = error, the motor stays off. Without this the distances
   may be wrong and MC_Home may search for a switch.

   Outputs: %QX2.0 drive on   .1 moving   .2 waiting at A or B   .3 error

   1 unit = 1 mm = 100 drive units: gear 131072:2000, 20 mm/rev. *)

PROGRAM main
  VAR CONSTANT
    ALIAS  : UINT  := 1;         (* Alias ID set on the drive: C13.01 of the AS715N *)
    POS_A  : LREAL := 0.0;       (* mm    *)
    POS_B  : LREAL := 50.0;      (* mm    *)
    MARGIN : LREAL := 1.0;       (* mm; a target further outside A..B is refused *)
    VEL    : LREAL := 10.0;      (* mm/s; the drive limits at 0x607F = 1000 mm/s *)
    ACC    : LREAL := 5000.0;    (* mm/s2 *)
    WINDOW : LREAL := 0.05;      (* mm, position reached *)
    DWELL  : TIME  := T#500ms;   (* wait at A and B *)
    N_SET  : INT   := 7;         (* number of settings in step 5 *)
  END_VAR
  VAR
    do_on     AT %QX2.0 : BOOL;
    do_moving AT %QX2.1 : BOOL;
    do_wait   AT %QX2.2 : BOOL;
    do_error  AT %QX2.3 : BOOL;

    axis    : AXIS_REF_SM3;
    drive   : ETC_AxisDS402;
    power   : MC_Power;
    reset   : MC_Reset;
    home    : MC_Home;
    move    : MC_MoveAbsolute;
    sdo     : ETC_CO_SdoWriteDWord;
    t_step  : TON;
    step    : INT;      (* 0 wait for the drive, 5 settings, 10 reset, 20 on, 22 homing mode,
                           24 home, 26 position mode, 30 move, 40 wait, 90 error *)
    old     : INT;
    target  : LREAL;
    cycles  : UDINT;
    n_set_i : INT := 1;          (* setting being written *)
    write   : BOOL;
    s_index : WORD;
    s_sub   : BYTE;
    s_value : DWORD;
    s_len   : USINT;
  END_VAR

  axis.fScalefactor     := 100.0;
  axis.fSWLimitNegative := MIN(POS_A, POS_B) - MARGIN;
  axis.fSWLimitPositive := MAX(POS_A, POS_B) + MARGIN;
  axis.bSWLimitEnable   := TRUE;
  drive(Axis := axis, uiAlias := ALIAS, fStandstillVelocity := 1.0);   (* first, every scan *)

  t_step(IN := step = old, PT := T#1h);     (* ET = time in this step *)
  old := step;

  CASE step OF
    0:  IF NOT drive.xOnline OR drive.xLocked THEN old := -1;     (* 1 s without interruption *)
        ELSIF t_step.ET >= T#1s THEN step := 5; END_IF
    5:  IF NOT drive.xOnline OR sdo.xError THEN
          step := 90;
        ELSIF sdo.xDone THEN
          write := FALSE;                   (* one scan FALSE, then the next one *)
          IF n_set_i >= N_SET THEN step := 10; ELSE n_set_i := n_set_i + 1; END_IF
        ELSIF NOT sdo.xBusy THEN
          write := TRUE;
        END_IF
    10: IF t_step.ET >= T#500ms THEN step := 20; END_IF
    20: IF axis.bError OR power.Error OR NOT drive.xOnline OR t_step.ET >= T#3s THEN
          step := 90;
        ELSIF power.Status AND drive.xEnabled THEN
          step := 22;
        END_IF
    22: axis.Drive.Modes_of_operation := 6;      (* first the mode, then MC_Home: else the *)
        IF axis.Drive.Modes_of_operation_display = 6 THEN    (* block drops Operation enabled *)
          step := 24;
        END_IF
    24: IF home.Done AND ABS(axis.fActPosition) < WINDOW THEN step := 26; END_IF
    26: axis.Drive.Modes_of_operation := 1;
        IF axis.Drive.Modes_of_operation_display = 1 AND t_step.ET >= T#100ms THEN
          target := POS_B;
          step := 30;
        END_IF
    30: IF move.Done AND ABS(axis.fActPosition - target) < WINDOW THEN step := 40; END_IF
    40: IF t_step.ET >= DWELL THEN
          IF target = POS_A THEN target := POS_B; cycles := cycles + 1;
          ELSE target := POS_A; END_IF
          step := 30;
        END_IF
  END_CASE
  IF step >= 22 AND step <= 26 AND (home.Error OR step = old AND t_step.ET >= T#3s) THEN
    step := 90;
  END_IF
  IF step >= 22 AND step <= 40 AND (axis.bError OR power.Error OR move.Error OR drive.xLocked
                                   OR NOT drive.xOnline OR NOT drive.xEnabled) THEN
    step := 90;
  END_IF

  CASE n_set_i OF       (* in drive units; same values as PLC_DRIVE_* in firmware/plc_config.h *)
    1: s_index := 16#6091; s_sub := 1; s_len := 4; s_value := 131072;   (* gear motor *)
    2: s_index := 16#6091; s_sub := 2; s_len := 4; s_value := 2000;     (* gear shaft *)
    3: s_index := 16#6085; s_sub := 0; s_len := 4; s_value := 500000;   (* quick stop dec. *)
    4: s_index := 16#6065; s_sub := 0; s_len := 4; s_value := 6554;     (* following error *)
    5: s_index := 16#6067; s_sub := 0; s_len := 4; s_value := 1;        (* position window *)
    6: s_index := 16#6098; s_sub := 0; s_len := 1; s_value := 35;       (* home = here *)
    7: s_index := 16#607C; s_sub := 0; s_len := 4; s_value := 0;        (* home offset *)
  END_CASE
  sdo(xExecute := step = 5 AND write, uiDevice := drive.uiDevice, wIndex := s_index,
      bySubindex := s_sub, udiTimeOut := 1000, dwData := s_value, usiDataLength := s_len);

  power(Axis := axis, Enable := step >= 20 AND step <= 40);
  reset(Axis := axis, Execute := step = 10 AND t_step.ET < T#200ms);
  (* one motion block at a time: they write the same controlword *)
  IF step = 24 OR step = 26 THEN home(Axis := axis, Execute := step = 24); END_IF
  IF step >= 30 THEN
    move(Axis := axis, Execute := step = 30, Position := target, Velocity := VEL,
         Acceleration := ACC, Deceleration := ACC);
  END_IF

  do_on     := drive.xEnabled;
  do_moving := step = 30;
  do_wait   := step = 40;
  do_error  := step = 90;
END_PROGRAM

CONFIGURATION CONFIG0
  RESOURCE RES0 ON PLC
    TASK FAST(INTERVAL := T#10ms, PRIORITY := 1);
    PROGRAM INST_MAIN WITH FAST : main;
  END_RESOURCE
END_CONFIGURATION
