(* Example: write one CoE object (SDO) with ETC_CO_SdoWrite, see etc_co_sdo.st.
   Nothing is written until the button on GPIO3 is pressed: one write per press.

   Before flashing, set uiDevice, wIndex and the value for your own slave.
   Now: 16#6067 (position window) of the second slave on the bus, value 734 =
   the default in the ESI file of the StepperOnline A6 servo, in units of the
   drive. Do not use an object that is in the PDO of the slave: the cyclic data
   overwrites it. *)
PROGRAM main
  VAR
    button_in AT %IX200.3 : BOOL;   (* GPIO3, contact to GND: pressed = FALSE *)
    q_done    AT %QX201.0 : BOOL;   (* GPIO8:  written *)
    q_busy    AT %QX201.1 : BOOL;   (* GPIO9:  busy *)
    q_error   AT %QX201.2 : BOOL;   (* GPIO10: error, reason in the next two *)
    q_refused AT %QX201.3 : BOOL;   (* GPIO11: refused by the slave (udiSdoAbort) *)
    q_timeout AT %QX201.4 : BOOL;   (* GPIO12: no reply in time *)

    debounce     : TON;
    sdo          : ETC_CO_SdoWrite;
    pos_window   : UDINT := 734;    (* type = size of the object: 4 bytes *)
  END_VAR

  debounce(IN := NOT button_in, PT := T#50ms);

  sdo(xExecute   := debounce.Q,
      uiDevice   := 1002,           (* 1001 = first slave, couplers count *)
      wIndex     := 16#6067,
      bySubindex := 0,
      udiTimeOut := 1000,           (* ms *)
      pBuffer    := ADR(pos_window),
      szSize     := SIZEOF(pos_window));

  (* The result stays until the button is released. *)
  q_done    := sdo.xDone;
  q_busy    := sdo.xBusy;
  q_error   := sdo.xError;
  q_refused := sdo.xError AND sdo.eError = ETC_CO_ERROR.ETC_CO_FIRST_ERROR;
  q_timeout := sdo.xError AND sdo.eError = ETC_CO_ERROR.ETC_CO_TIMEOUT;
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
