(* Shuttle with a CiA 402 drive (drive 0 on the EtherCAT bus, firmware/drive.h):
   continuously between POS_A and POS_B, with the function blocks of the library
   plcopen-softmotion (MC_Power, MC_Home, MC_MoveAbsolute, MC_Reset).

   LOOK OUT: NO INPUTS, THE MOTOR STARTS BY ITSELF about 2 s after the bus is up,
   also after every power-up of the board. Stop: 's' in the USB console (quick stop,
   drive off) or the emergency stop / STO of the drive. Start again: 'x' (restart).
   This is no safety function.

   At every start the present position becomes 0 (MC_Home, method 35, no motion), then
   the motor moves to POS_B. LOOK OUT: after a restart halfway, 0 is at that place, so
   the shuttle shifts: keep the travel free from there in the plus direction.
   A fault, a lost bus or a drive that switches off: stop and stay off, until 'x'.
   Only a fault that is already there at the start is reset, once.

   Outputs: %QX2.0 drive on   .1 moving   .2 waiting at A or B   .3 error

   1 unit = 1 mm = 100 drive units: gear 131072:2000, 20 mm/rev. *)

PROGRAM main
  VAR CONSTANT
    POS_A  : LREAL := 0.0;       (* mm    *)
    POS_B  : LREAL := 500.0;     (* mm    *)
    VEL    : LREAL := 1000.0;      (* mm/s; the drive limits at 0x607F = 1000 mm/s *)
    ACC    : LREAL := 5000.0;      (* mm/s2 *)
    WINDOW : LREAL := 0.05;      (* mm, position reached *)
    DWELL  : TIME  := T#500ms;   (* wait at A and B *)
  END_VAR
  VAR
    i_status  AT %IW300 : UINT;
    i_error   AT %IW301 : UINT;
    i_mode    AT %IB300 : SINT;
    i_online  AT %IX301.0 : BOOL;
    i_pos     AT %ID300 : DINT;
    i_vel     AT %ID301 : DINT;
    q_control AT %QW300 : UINT;
    q_mode    AT %QB300 : SINT;
    q_pos     AT %QD300 : DINT;
    q_pvel    AT %QD301 : UDINT;
    q_acc     AT %QD302 : UDINT;
    q_dec     AT %QD303 : UDINT;
    q_tvel    AT %QD304 : DINT;
    do_on     AT %QX2.0 : BOOL;
    do_moving AT %QX2.1 : BOOL;
    do_wait   AT %QX2.2 : BOOL;
    do_error  AT %QX2.3 : BOOL;

    axis    : AXIS_REF_SM3;
    bridge  : SM_Drive_GenericDS402;
    power   : MC_Power;
    reset   : MC_Reset;
    home    : MC_Home;
    move    : MC_MoveAbsolute;
    t_step  : TON;
    step    : INT;      (* 0 wait for the drive, 10 reset, 20 on, 22 homing mode, 24 home,
                           26 position mode, 30 move, 40 wait, 90 error *)
    old     : INT;
    target  : LREAL;
    seen    : BOOL;     (* the drive has taken over the setpoint; Done is TRUE too early *)
    cycles  : UDINT;
  END_VAR

  axis.fScalefactor := 100.0;
  bridge(Axis := axis, wStatusWord := i_status, siModesDisplay := i_mode,
         diActualPosition := i_pos, diActualVelocity := i_vel, bOnline := i_online);

  t_step(IN := step = old, PT := T#1h);     (* ET = time in this step *)
  old := step;

  CASE step OF
    0:  IF NOT i_online THEN old := -1;     (* 1 s online without interruption *)
        ELSIF t_step.ET >= T#1s THEN step := 10; END_IF
    10: IF t_step.ET >= T#500ms THEN step := 20; END_IF
    20: IF axis.bError OR power.Error OR NOT i_online OR t_step.ET >= T#3s THEN
          step := 90;
        ELSIF power.Status AND axis.bRegulatorRealState THEN
          step := 22;
        END_IF
    22: axis.Drive.Modes_of_operation := 6;      (* first the mode, then MC_Home: else the *)
        IF i_mode = 6 THEN step := 24; END_IF    (* block drops Operation enabled          *)
    24: IF home.Done AND ABS(axis.fActPosition) < WINDOW THEN step := 26; END_IF
    26: axis.Drive.Modes_of_operation := 1;
        IF i_mode = 1 AND t_step.ET >= T#100ms THEN target := POS_B; step := 30; END_IF
    30: IF seen AND move.Done AND ABS(axis.fActPosition - target) < WINDOW THEN
          step := 40;
        END_IF
    40: IF t_step.ET >= DWELL THEN
          IF target = POS_A THEN target := POS_B; cycles := cycles + 1;
          ELSE target := POS_A; END_IF
          step := 30;
        END_IF
  END_CASE
  IF step >= 22 AND step <= 26 AND (home.Error OR step = old AND t_step.ET >= T#3s) THEN
    step := 90;
  END_IF
  IF step >= 22 AND step <= 40 AND (axis.bError OR power.Error OR move.Error OR NOT i_online
                                   OR NOT axis.bRegulatorRealState) THEN
    step := 90;
  END_IF

  power(Axis := axis, Enable := step >= 20 AND step <= 40);
  reset(Axis := axis, Execute := step = 10 AND t_step.ET < T#200ms);
  (* one motion block at a time: they write the same controlword *)
  IF step = 24 OR step = 26 THEN home(Axis := axis, Execute := step = 24); END_IF
  IF step >= 30 THEN
    move(Axis := axis, Execute := step = 30, Position := target, Velocity := VEL);
  END_IF
  IF step <> 30 THEN seen := FALSE;
  ELSIF move.Busy THEN seen := TRUE; END_IF

  do_on     := axis.bRegulatorRealState;
  do_moving := step = 30;
  do_wait   := step = 40;
  do_error  := step = 90;

  q_control := bridge.wControlWord;
  q_mode    := bridge.siModes;
  q_pos     := bridge.diTargetPosition;
  q_pvel    := bridge.udiProfileVelocity;
  q_acc     := LREAL_TO_UDINT(ACC * axis.fIncPerUnit);
  q_dec     := q_acc;
  q_tvel    := bridge.diTargetVelocity;
END_PROGRAM

CONFIGURATION CONFIG0
  RESOURCE RES0 ON PLC
    TASK FAST(INTERVAL := T#10ms, PRIORITY := 1);
    PROGRAM INST_MAIN WITH FAST : main;
  END_RESOURCE
END_CONFIGURATION
