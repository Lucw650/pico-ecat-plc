(* ScaleInt: value / divisor, limited between 0 and max. Function without memory. *)
FUNCTION ScaleInt : INT
  VAR_INPUT
    value   : INT;
    divisor : INT;
    max     : INT;
  END_VAR
  ScaleInt := LIMIT(0, value / divisor, max);
END_FUNCTION
