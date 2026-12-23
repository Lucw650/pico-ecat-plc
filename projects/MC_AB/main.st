(* Example: CiA402 drive (AS715N) on EtherCAT with the MC_ blocks: home, then
   from A to B and back. See etc_axis.st and docs/how_it_works.txt, 13.

   THE AXIS MOVES. Connect a hardware emergency stop (STO) first, and set the
   constants below for your machine. All values are in user units of the drive;
   the values here are small and slow on purpose. *)
PROGRAM main
  VAR CONSTANT
    POS_A        : LREAL := 0.0;      (* user units     *)
    POS_B        : LREAL := 100.0;
    LIMIT_NEG    : LREAL := -10.0;    (* a target outside is refused *)
    LIMIT_POS    : LREAL := 1000.0;
    SPEED        : LREAL := 500.0;    (* user units/s   *)
    RAMP         : LREAL := 5000.0;   (* user units/s2  *)
    REQUIRE_HOME : BOOL := TRUE;      (* FALSE: also move without homing *)
  END_VAR
  VAR
    (* contacts to GND: closed = FALSE *)
    sw_enable AT %IX200.0 : BOOL;     (* GPIO0: switch, closed = on *)
    b_home    AT %IX200.1 : BOOL;     (* GPIO1: button *)
    b_a       AT %IX200.2 : BOOL;     (* GPIO2: button, go to A *)
    b_b       AT %IX200.3 : BOOL;     (* GPIO3: button, go to B *)
    b_stop    AT %IX200.4 : BOOL;     (* GPIO4: button that OPENS; a broken wire = stop *)
    b_reset   AT %IX200.5 : BOOL;     (* GPIO5: button *)
    q_enabled AT %QX201.0 : BOOL;     (* GPIO8  *)
    q_error   AT %QX201.1 : BOOL;     (* GPIO9  *)
    q_homed   AT %QX201.2 : BOOL;     (* GPIO10 *)
    q_there   AT %QX201.3 : BOOL;     (* GPIO11: at the target *)

    ax    : AXIS_REF_SM3;
    drive : ETC_AxisDS402;
    power : MC_Power;
    reset : MC_Reset;
    stopb : MC_Stop;
    move  : MC_MoveAbsolute;
    home  : MC_Home;

    xArmed  : BOOL;                   (* switch has been off since the start *)
    xHome   : BOOL;
    xMove   : BOOL;
    fTarget : LREAL;
    trHome  : R_TRIG;
    trA     : R_TRIG;
    trB     : R_TRIG;
  END_VAR

  ax.fSWLimitNegative := LIMIT_NEG;
  ax.fSWLimitPositive := LIMIT_POS;
  ax.bSWLimitEnable   := TRUE;

  drive(Axis := ax, iAxis := 0);      (* first; then the MC_ blocks in this order *)

  trHome(CLK := NOT b_home);
  trA(CLK := NOT b_a);
  trB(CLK := NOT b_b);
  IF sw_enable THEN
    xArmed := TRUE;
  END_IF;

  (* Only when enabled, not stopped and the last command has been closed: Execute
     must have been FALSE for one scan. *)
  IF drive.xEnabled AND NOT b_stop AND NOT xHome AND NOT xMove
     AND NOT home.Done AND NOT home.Error AND NOT move.Done AND NOT move.Error THEN
    IF trHome.Q THEN
      xHome := TRUE;
      q_homed := FALSE;
      q_there := FALSE;
    ELSIF (trA.Q OR trB.Q) AND (q_homed OR NOT REQUIRE_HOME) THEN
      fTarget := POS_A;
      IF trB.Q THEN
        fTarget := POS_B;
      END_IF;
      xMove := TRUE;
      q_there := FALSE;
    END_IF;
  END_IF;

  power(Axis := ax, Enable := xArmed AND NOT sw_enable);
  reset(Axis := ax, Execute := NOT b_reset);
  stopb(Axis := ax, Execute := b_stop, Deceleration := RAMP);
  move(Axis := ax, Execute := xMove, Position := fTarget, Velocity := SPEED,
       Acceleration := RAMP, Deceleration := RAMP);
  home(Axis := ax, Execute := xHome);

  IF xHome AND (home.Done OR home.Error) THEN
    q_homed := home.Done;
    xHome := FALSE;
  END_IF;
  IF xMove AND (move.Done OR move.Error) THEN
    q_there := move.Done;
    xMove := FALSE;
  END_IF;
  IF NOT drive.xOnline THEN           (* the drive may have lost its position *)
    q_homed := FALSE;
    q_there := FALSE;
  END_IF;

  q_enabled := drive.xEnabled;
  q_error   := power.Error OR ax.bError;
END_PROGRAM

CONFIGURATION CONFIG0
  VAR_GLOBAL
    CLOCK AT %IB93 : BYTE;   (* clock byte, see projects/README.md *)
  END_VAR
  RESOURCE RES0 ON PLC
    TASK FAST(INTERVAL := T#10ms, PRIORITY := 1);
    PROGRAM INST_MAIN WITH FAST : main;
  END_RESOURCE
END_CONFIGURATION
