PROGRAM main
  VAR_EXTERNAL
    CLOCK : BYTE;              (* clock byte %IB93 *)
  END_VAR
  VAR
    LED AT %QX203.1 : BOOL;    (* LED on the board *)
  END_VAR

  LED := CLOCK.5;              (* 1 Hz: 500 ms on, 500 ms off *)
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
