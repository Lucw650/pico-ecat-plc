PROGRAM main
  VAR
  END_VAR

END_PROGRAM

CONFIGURATION CONFIG0
  VAR_GLOBAL
    (* Clock byte and its bits, see projects/README.md. Use: VAR_EXTERNAL Clock_1Hz : BOOL; END_VAR *)
    CLOCK         AT %IB93   : BYTE;
    Clock_10Hz    AT %IX93.0 : BOOL;
    Clock_5Hz     AT %IX93.1 : BOOL;
    Clock_2_5Hz   AT %IX93.2 : BOOL;
    Clock_2Hz     AT %IX93.3 : BOOL;
    Clock_1_25Hz  AT %IX93.4 : BOOL;
    Clock_1Hz     AT %IX93.5 : BOOL;
    Clock_0_625Hz AT %IX93.6 : BOOL;
    Clock_0_5Hz   AT %IX93.7 : BOOL;
  END_VAR
  RESOURCE RES0 ON PLC
    TASK FAST(INTERVAL := T#10ms, PRIORITY := 1);
    PROGRAM INST_MAIN WITH FAST : main;
  END_RESOURCE
END_CONFIGURATION
