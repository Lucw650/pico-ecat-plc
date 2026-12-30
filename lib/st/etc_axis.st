(* etc_axis.st - CiA402 drive on EtherCAT for the MC_ blocks of STruC++
   (plcopen-softmotion). Part of the library pico-ecat: nothing to copy.
   See docs/how_it_works.txt, 13.

   Call ETC_AxisDS402 once per scan for every drive, BEFORE the MC_ blocks, and
   the MC_ blocks always in this order (they share the controlword):

     drive(Axis := ax, uiAlias := 1);     or  drive(Axis := ax, iAxis := 0);
     power(Axis := ax, Enable := ...);
     reset(Axis := ax, Execute := ...);
     stop (Axis := ax, Execute := ...);
     move (Axis := ax, Execute := ...);
     home (Axis := ax, Execute := ...);

   Which drive: uiAlias = the Alias ID set on the drive (1..255, AS715N: C13.01), so
   the place in the cable does not matter. Every drive its own. Not found, or two
   drives with the same one: the axis stays offline, never another drive instead.
   uiAlias = 0 (default): iAxis = place among the drives on the bus. That number
   shifts when a drive in front is added, removed or fails.

   Positions, velocities and accelerations are in user units of the drive.

   - Per axis one stop block (MC_Stop OR MC_Halt) and one move block
     (MC_MoveAbsolute OR MC_MoveRelative): a second one, even with Execute FALSE,
     switches off the bits of the first.
   - After a PLC stop, a fault or lost communication the axis stays off until
     Enable of MC_Power has been FALSE. Connect Enable to a switch or button,
     never to TRUE.
   - MC_Power.Status stays TRUE after an error: use xEnabled of this block.
   - A movement that is stopped ends with Error, not with CommandAborted.
   - MC_MoveVelocity is not supported.
   - MC_Home: method, speeds and offset (6098, 6099, 607C) are set on the drive;
     its input Position does nothing.
   - Limits: 607D is read-only on the AS715N. Set Axis.fSWLimitNegative,
     Axis.fSWLimitPositive and Axis.bSWLimitEnable; a target outside is refused. *)

FUNCTION ETC_ToUDINT : UDINT      (* negative = 0, too large = the maximum *)
  VAR_INPUT
    fValue : LREAL;
  END_VAR
  IF fValue <= 0.0 THEN
    ETC_ToUDINT := 0;
  ELSIF fValue >= 4294967295.0 THEN
    ETC_ToUDINT := 4294967295;
  ELSE
    ETC_ToUDINT := LREAL_TO_UDINT(fValue);
  END_IF;
END_FUNCTION

FUNCTION ETC_ToDINT : DINT
  VAR_INPUT
    fValue : LREAL;
  END_VAR
  IF fValue <= -2147483647.0 THEN
    ETC_ToDINT := -2147483647;
  ELSIF fValue >= 2147483647.0 THEN
    ETC_ToDINT := 2147483647;
  ELSE
    ETC_ToDINT := LREAL_TO_DINT(fValue);
  END_IF;
END_FUNCTION

FUNCTION_BLOCK ETC_AxisDS402
  VAR_IN_OUT
    Axis : AXIS_REF_SM3;
  END_VAR
  VAR_INPUT
    iAxis               : INT;             (* 0 = first drive on the bus, see the log *)
    uiAlias             : UINT := 0;       (* Alias ID of the drive; 0 = use iAxis *)
    fStandstillVelocity : LREAL := 100.0;  (* up to this velocity = standstill [u/s] *)
  END_VAR
  VAR_OUTPUT
    xOnline         : BOOL;    (* drive in OP *)
    xEnabled        : BOOL;    (* the drive itself reports operation enabled *)
    xLocked         : BOOL;    (* off by the guard: make Enable of MC_Power FALSE *)
    uiErrorCode     : UINT;    (* 603F *)
    udiDigitalInput : UDINT;   (* 60FD: bit 0 neg. limit, 1 pos. limit, 2 home *)
    uiDevice        : UINT;    (* for uiDevice of the SDO blocks; 0 = no such drive *)
  END_VAR
  VAR
    bridge        : SM_Drive_GenericDS402;
    uiControl     : UINT;
    siMode        : SINT;
    diTarget      : DINT;
    udiVel        : UDINT;
    udiAcc        : UDINT;
    udiDec        : UDINT;
    diMin         : DINT;
    diMax         : DINT;
    udiStandstill : UDINT;
    uiStatus      : UINT;
    siModeAct     : SINT;
    diPos         : DINT;
    diVel         : DINT;
    usiFlags      : USINT;
  END_VAR

  uiControl := Axis.Drive.ControlWord;
  siMode    := Axis.Drive.Modes_of_operation;
  diTarget  := Axis.Drive.Target_Position;
  udiVel    := Axis.Drive.Profile_Velocity;
  udiAcc    := ETC_ToUDINT(Axis.fSetAcceleration * Axis.fIncPerUnit);
  udiDec    := ETC_ToUDINT(Axis.fSetDeceleration * Axis.fIncPerUnit);
  udiStandstill := ETC_ToUDINT(fStandstillVelocity * Axis.fIncPerUnit);
  diMin := 0;
  diMax := 0;
  IF Axis.bSWLimitEnable THEN
    diMin := ETC_ToDINT(Axis.fSWLimitNegative * Axis.fIncPerUnit);
    diMax := ETC_ToDINT(Axis.fSWLimitPositive * Axis.fIncPerUnit);
  END_IF;

  {external
#ifndef __wasm__
    uint16_t etc_axis_exchange(int16_t axis, uint16_t alias, uint16_t cw, int8_t mode,
                               int32_t target, uint32_t vel, uint32_t acc, uint32_t dec, int32_t min, int32_t max,
                               uint32_t standstill, int8_t *mode_act, int32_t *pos,
                               int32_t *vel_act, uint16_t *error, uint32_t *din, uint8_t *flags,
                               uint16_t *device);
#endif
    int8_t mode_act = SIMODEACT;
    int32_t pos = DIPOS, vel_act = DIVEL;
    uint16_t error = UIERRORCODE;
    uint32_t din = UDIDIGITALINPUT;
    uint8_t flags = 0;
    uint16_t device = 0;
#ifdef __wasm__   // simulator of the OpenPLC Editor: no bus, the axis stays offline
    flags = 4;
    UISTATUS = 0x0008;
#else
    UISTATUS = etc_axis_exchange(IAXIS, UIALIAS, UICONTROL, SIMODE, DITARGET, UDIVEL, UDIACC, UDIDEC,
                                 DIMIN, DIMAX, UDISTANDSTILL, &mode_act, &pos, &vel_act, &error,
                                 &din, &flags, &device);
#endif
    SIMODEACT = mode_act;
    DIPOS = pos;
    DIVEL = vel_act;
    UIERRORCODE = error;
    UDIDIGITALINPUT = din;
    USIFLAGS = flags;
    UIDEVICE = device;
  }
  xOnline  := usiFlags.0;
  xEnabled := usiFlags.1;
  xLocked  := usiFlags.2;

  bridge(Axis := Axis, wStatusWord := uiStatus, siModesDisplay := siModeAct,
         diActualPosition := diPos, diActualVelocity := diVel, bOnline := xOnline);
END_FUNCTION_BLOCK
