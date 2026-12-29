(* Test of more CiA 402 function blocks (library plcopen-softmotion of STruC++) on
   drive 0: MC_MoveAbsolute, MC_MoveVelocity, MC_Halt, MC_Home, MC_ReadStatus and
   MC_ReadActualPosition. Shuttle, MC_MoveRelative, MC_Stop: projects/cia402_test.

   Keys in the USB console (each press toggles, all off on disconnect):
     0  drive on; the position at that moment is ORIGIN
     1  on: MC_MoveAbsolute to ORIGIN + 10 mm
     2  on: MC_MoveAbsolute to ORIGIN
     3  reset a drive fault
     4  MC_MoveVelocity 5 mm/s while on; off = stop
     5  MC_Halt while on. The AS715N drops the move: it does not continue after
        release (other CiA 402 drives may)
     6  on: MC_Home, the present position becomes 0 without motion (method 35,
        PLC_DRIVE_HOME_METHOD in plc_config.h); ORIGIN is 0 from then on
     7  a new MC_MoveAbsolute replaces the running one at once (see below)
   Further than LIMIT from ORIGIN: halt, until the drive has been off.

   Outputs: %QX2.0 on  .1 busy  .2 done  .3 error
            %QX3.0 standstill  .1 discrete motion  .2 continuous motion  .3 in velocity

   Rules for these blocks (measured on the AS715N):
   - Done of MC_MoveAbsolute also becomes TRUE when the move is halted halfway:
     compare the position too. Done of MC_Halt and MC_Stop never comes, and
     MC_ReadStatus never gives StandStill (statusword bit 14 stays 0).
   - MC_Home: switch the drive to mode 6 first, else the block may start before the
     drive has changed mode and then drops Operation enabled. Its input Position does
     nothing: the home offset is object 0x607C. Check the position after Done.
   - Acceleration and Deceleration are not passed on: use %QD302 and %QD303.
   - They all write the same controlword: call only the active motion block, and
     call it with Execute FALSE for some scans before another one takes over.
   - BufferMode works the other way round: mcbm_aborting (default) lets the drive
     finish the running move first, any other value sets bit 5 of the controlword
     (change set immediately).
   1 unit = 1 mm = 100 drive units: gear 131072:2000, 20 mm/rev. No safety function. *)

PROGRAM main
  VAR CONSTANT
    DIST  : LREAL := 10.0;     (* mm    *)
    VEL   : LREAL := 5.0;      (* mm/s  *)
    ACC   : LREAL := 50.0;     (* mm/s2 *)
    LIMIT : LREAL := 30.0;     (* mm    *)
    RELEASE_SCANS : INT := 10;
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

    k_on    AT %IX94.0 : BOOL;
    k_out   AT %IX94.1 : BOOL;
    k_back  AT %IX94.2 : BOOL;
    k_reset AT %IX94.3 : BOOL;
    k_vel   AT %IX94.4 : BOOL;
    k_halt  AT %IX94.5 : BOOL;
    k_home  AT %IX94.6 : BOOL;
    k_now   AT %IX94.7 : BOOL;
    do_on      AT %QX2.0 : BOOL;
    do_busy    AT %QX2.1 : BOOL;
    do_done    AT %QX2.2 : BOOL;
    do_error   AT %QX2.3 : BOOL;
    do_still   AT %QX3.0 : BOOL;
    do_discr   AT %QX3.1 : BOOL;
    do_cont    AT %QX3.2 : BOOL;
    do_invel   AT %QX3.3 : BOOL;

    axis    : AXIS_REF_SM3;
    bridge  : SM_Drive_GenericDS402;
    power   : MC_Power;
    reset   : MC_Reset;
    halt    : MC_Halt;
    mv_abs  : MC_MoveAbsolute;
    mv_vel  : MC_MoveVelocity;
    home    : MC_Home;
    rd_stat : MC_ReadStatus;
    rd_pos  : MC_ReadActualPosition;
    r_on, r_out, r_back, r_vel, r_home : R_TRIG;
    f_vel, f_home : F_TRIG;
    buf     : MC_BUFFER_MODE;
    origin, target : LREAL;
    cmd, nxt : INT;            (* 0 none, 1 MC_MoveAbsolute, 3 MC_MoveVelocity, 6 MC_Home *)
    release : INT;             (* scans left with Execute FALSE *)
    exec, on, limited, seen : BOOL;
  END_VAR

  axis.fScalefactor := 100.0;
  bridge(Axis := axis, wStatusWord := i_status, siModesDisplay := i_mode,
         diActualPosition := i_pos, diActualVelocity := i_vel, bOnline := i_online);
  rd_pos(Axis := axis, Enable := TRUE);
  rd_stat(Axis := axis, Enable := TRUE);

  power(Axis := axis, Enable := k_on AND i_online AND NOT k_reset);
  reset(Axis := axis, Execute := k_reset);
  on := power.Status AND NOT axis.bError;

  r_on(CLK := on);
  IF r_on.Q THEN origin := rd_pos.Position; END_IF
  IF NOT k_on THEN limited := FALSE;
  ELSIF cmd = 6 THEN origin := rd_pos.Position;      (* the position jumps to 0 *)
  ELSIF on AND ABS(rd_pos.Position - origin) > LIMIT THEN limited := TRUE; END_IF
  halt(Axis := axis, Execute := k_halt OR limited);

  (* commands: on the edge of a key *)
  r_out(CLK := k_out);
  r_back(CLK := k_back);
  r_vel(CLK := k_vel);
  f_vel(CLK := k_vel);
  r_home(CLK := k_home);
  f_home(CLK := k_home);
  IF NOT on OR limited THEN
    IF nxt <> 0 THEN nxt := 0; release := RELEASE_SCANS; END_IF
  ELSIF r_out.Q THEN
    nxt := 1; target := origin + DIST; release := RELEASE_SCANS;
  ELSIF r_back.Q THEN
    nxt := 1; target := origin; release := RELEASE_SCANS;
  ELSIF r_vel.Q THEN
    nxt := 3; release := RELEASE_SCANS;
  ELSIF r_home.Q THEN
    nxt := 6; release := RELEASE_SCANS;
  ELSIF f_vel.Q AND nxt = 3 OR f_home.Q AND nxt = 6 THEN
    nxt := 0; release := RELEASE_SCANS;
  END_IF

  (* Release the old command first. After MC_MoveVelocity also wait for standstill:
     changing the mode switches the power stage off for a moment. *)
  exec := release = 0 AND cmd <> 0;
  IF release > 0 AND NOT (cmd = 3 AND on AND ABS(axis.fActVelocity) > 1.0) THEN
    release := release - 1;
    IF release = 0 THEN cmd := nxt; END_IF
  END_IF

  IF k_now THEN buf := MC_BUFFER_MODE.mcbm_buffered; ELSE buf := MC_BUFFER_MODE.mcbm_aborting; END_IF
  IF NOT exec THEN seen := FALSE; END_IF
  CASE cmd OF
    1: mv_abs(Axis := axis, Execute := exec, Position := target, Velocity := VEL, BufferMode := buf);
       IF exec AND mv_abs.Busy THEN seen := TRUE; END_IF   (* Done is TRUE too early *)
    3: mv_vel(Axis := axis, Execute := exec, Velocity := VEL);
    6: IF exec AND i_mode <> 6 THEN axis.Drive.Modes_of_operation := 6;
       ELSE home(Axis := axis, Execute := exec); END_IF
  END_CASE

  do_on    := axis.bRegulatorRealState;
  do_busy  := exec AND (cmd = 3 OR cmd = 1 AND NOT (seen AND mv_abs.Done) OR cmd = 6 AND NOT home.Done);
  do_done  := exec AND (cmd = 1 AND seen AND mv_abs.Done
              OR cmd = 6 AND home.Done AND ABS(rd_pos.Position) < 0.05);
  do_error := axis.bError OR power.Error OR limited OR NOT i_online
              OR cmd = 1 AND mv_abs.Error OR cmd = 3 AND mv_vel.Error OR cmd = 6 AND home.Error;
  do_still := rd_stat.StandStill;
  do_discr := rd_stat.DiscreteMotion;
  do_cont  := rd_stat.ContinuousMotion;
  do_invel := exec AND cmd = 3 AND mv_vel.InVelocity;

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
