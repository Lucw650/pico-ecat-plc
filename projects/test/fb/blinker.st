(* Blinking light: q toggles every 'period' while 'enable' is TRUE; 'enable' FALSE = q off.
   Every instance has its own timer and state. *)
FUNCTION_BLOCK Blinker
  VAR_INPUT
    enable : BOOL;
    period : TIME;
  END_VAR
  VAR_OUTPUT
    q : BOOL;
  END_VAR
  VAR
    t : TON;
  END_VAR
  t(IN := enable AND NOT t.Q, PT := period);   (* TON that restarts itself *)
  IF t.Q THEN
    q := NOT q;
  END_IF;
  IF NOT enable THEN
    q := FALSE;
  END_IF;
END_FUNCTION_BLOCK
