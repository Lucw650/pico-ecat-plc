(* etc_co_sdo.st - write CoE objects (SDO) from the PLC program.
   Same interface as ETC_CO_SdoWrite, ETC_CO_SdoWrite4 and ETC_CO_SdoWriteDWord
   of the CODESYS library IODrvEtherCAT / EtherCATStack.

   Part of the library pico-ecat: nothing to copy. The work is done by
   firmware/plc_sdo.cpp, see docs/how_it_works.txt, 12.

   xExecute   rising edge starts. When it goes FALSE before the end, the write
              goes on and xDone / xError is TRUE for one call.
   xAbort     TRUE: stop and reset the outputs. The slave may already have
              taken the value.
   uiDevice   1001 = first slave on the bus, 1002 = second, ... (couplers count)
   udiTimeOut in ms, including the wait for another SDO block; 0 = 1000 ms.
              After a timeout the slave may still have taken the value.
   pBuffer    ADR of ONE variable of 1, 2, 4 or 8 bytes (USINT, INT, DINT, REAL,
              LINT, ...), declared in the program itself, not VAR_EXTERNAL.
              Unlike CODESYS no ARRAY, STRUCT or STRING: STruC++ stores those with
              extra bytes in between. SIZEOF of an ARRAY gives
              ETC_CO_DATA_OVERFLOW; never fill in the size of an ARRAY by hand,
              that would send wrong data.
   Call the block every scan until xBusy is FALSE. *)

TYPE
  ETC_CO_ERROR : (
    ETC_CO_NO_ERROR      := 0,
    ETC_CO_FIRST_ERROR   := 1,     (* aborted by the slave, reason in udiSdoAbort *)
    ETC_CO_OTHER_ERROR   := 2,     (* no bus, no such slave, no CoE, wrong input  *)
    ETC_CO_DATA_OVERFLOW := 3,     (* szSize not 1, 2, 4 or 8 *)
    ETC_CO_TIMEOUT       := 4,
    ETC_CO_FIRST_MF      := 33,
    ETC_CO_LAST_ERROR    := 256
  );
  ETC_CO_MODE : (
    ETC_CO_AUTO      := 0,
    ETC_CO_EXPEDITED := 1,
    ETC_CO_SEGMENTED := 2
  );
END_TYPE

FUNCTION_BLOCK ETC_CO_SdoWrite
  VAR_INPUT
    xExecute   : BOOL;
    xAbort     : BOOL := FALSE;
    usiCom     : USINT := 1;       (* master, only 1 exists *)
    uiDevice   : UINT;
    usiChannel : USINT := 1;       (* not used *)
    wIndex     : WORD;
    bySubindex : BYTE;
    udiTimeOut : UDINT;
    pBuffer    : POINTER TO BYTE;  (* ADR(variable) *)
    szSize     : UDINT;            (* SIZEOF(variable) *)
    eMode      : ETC_CO_MODE := ETC_CO_AUTO;
  END_VAR
  VAR_OUTPUT
    xDone         : BOOL;
    xBusy         : BOOL;
    xError        : BOOL;
    eError        : ETC_CO_ERROR := ETC_CO_NO_ERROR;
    udiSdoAbort   : UDINT;
    szDataWritten : UDINT;
  END_VAR
  VAR
    xOld      : BOOL;
    xStart    : BOOL;
    xFinished : BOOL;
    diTicket  : DINT;              (* 0 = still waiting for its turn *)
    diResult  : DINT;              (* 0 = busy, 1 = done, < 0 = -ETC_CO_ERROR *)
    liStart   : LINT;              (* us *)
    diMode    : DINT;
  END_VAR

  xStart := xExecute AND NOT xOld AND NOT xBusy AND NOT xAbort;
  xOld := xExecute;

  IF xAbort AND xBusy THEN
    {external
#ifndef __wasm__
      void etc_sdo_cancel(int32_t ticket);
      etc_sdo_cancel(DITICKET);
#endif
    }
  END_IF;
  IF xAbort OR xStart OR (xFinished AND NOT xExecute) THEN
    xDone := FALSE;
    xBusy := FALSE;
    xError := FALSE;
    eError := ETC_CO_NO_ERROR;
    udiSdoAbort := 0;
    szDataWritten := 0;
    xFinished := FALSE;
  END_IF;
  IF xStart THEN
    xBusy := TRUE;
    diTicket := 0;
    {external
#ifndef __wasm__
      int64_t etc_sdo_now_us(void);
      LISTART = etc_sdo_now_us();
#endif
    }
  END_IF;

  IF xBusy THEN
    diMode := 0;
    IF eMode = ETC_CO_EXPEDITED THEN diMode := 1; END_IF;
    IF eMode = ETC_CO_SEGMENTED THEN diMode := 2; END_IF;
    {external
#ifdef __wasm__   // simulator of the OpenPLC Editor: no bus
      DIRESULT = -2;  // ETC_CO_OTHER_ERROR
#else
      int32_t etc_sdo_write(int32_t *ticket, int64_t t_start_us, uint8_t com, uint16_t device,
                            uint16_t index, uint8_t sub, uint32_t timeout_ms, const void *data,
                            uint32_t size, int32_t mode, uint32_t *abort_code, uint32_t *written);
      int32_t ticket = DITICKET;
      uint32_t abort_code = 0, written = 0;
      DIRESULT = etc_sdo_write(&ticket, LISTART, USICOM, UIDEVICE, WINDEX, BYSUBINDEX, UDITIMEOUT,
                               PBUFFER.get_void(), SZSIZE, DIMODE, &abort_code, &written);
      DITICKET = ticket;
      UDISDOABORT = abort_code;
      SZDATAWRITTEN = written;
#endif
    }
    IF diResult <> 0 THEN
      xBusy := FALSE;
      xFinished := TRUE;
      xDone := diResult > 0;
      xError := diResult < 0;
      CASE diResult OF
        -1: eError := ETC_CO_FIRST_ERROR;
        -2: eError := ETC_CO_OTHER_ERROR;
        -3: eError := ETC_CO_DATA_OVERFLOW;
        -4: eError := ETC_CO_TIMEOUT;
      END_CASE;
    END_IF;
  END_IF;
END_FUNCTION_BLOCK

(* 1, 2 or 4 bytes, in an array. *)
FUNCTION_BLOCK ETC_CO_SdoWrite4
  VAR_INPUT
    xExecute      : BOOL;
    xAbort        : BOOL := FALSE;
    usiCom        : USINT := 1;
    uiDevice      : UINT;
    usiChannel    : USINT := 1;
    wIndex        : WORD;
    bySubindex    : BYTE;
    udiTimeOut    : UDINT;
    abyData       : ARRAY[1..4] OF BYTE;
    usiDataLength : USINT;
  END_VAR
  VAR_OUTPUT
    xDone       : BOOL;
    xBusy       : BOOL;
    xError      : BOOL;
    eError      : ETC_CO_ERROR := ETC_CO_NO_ERROR;
    udiSdoAbort : UDINT;
  END_VAR
  VAR
    dw : ETC_CO_SdoWriteDWord;
  END_VAR
  dw(xExecute := xExecute, xAbort := xAbort, usiCom := usiCom, uiDevice := uiDevice,
     wIndex := wIndex, bySubindex := bySubindex, udiTimeOut := udiTimeOut,
     dwData := BYTE_TO_DWORD(abyData[1]) OR SHL(BYTE_TO_DWORD(abyData[2]), 8)
            OR SHL(BYTE_TO_DWORD(abyData[3]), 16) OR SHL(BYTE_TO_DWORD(abyData[4]), 24),
     usiDataLength := usiDataLength);
  xDone := dw.xDone;
  xBusy := dw.xBusy;
  xError := dw.xError;
  eError := dw.eError;
  udiSdoAbort := dw.udiSdoAbort;
END_FUNCTION_BLOCK

(* 1, 2 or 4 bytes, in a DWORD (low byte first). *)
FUNCTION_BLOCK ETC_CO_SdoWriteDWord
  VAR_INPUT
    xExecute      : BOOL;
    xAbort        : BOOL := FALSE;
    usiCom        : USINT := 1;
    uiDevice      : UINT;
    usiChannel    : USINT := 1;
    wIndex        : WORD;
    bySubindex    : BYTE;
    udiTimeOut    : UDINT;
    dwData        : DWORD;
    usiDataLength : USINT;
  END_VAR
  VAR_OUTPUT
    xDone       : BOOL;
    xBusy       : BOOL;
    xError      : BOOL;
    eError      : ETC_CO_ERROR := ETC_CO_NO_ERROR;
    udiSdoAbort : UDINT;
  END_VAR
  VAR
    fb : ETC_CO_SdoWrite;
    dwCopy : DWORD;
  END_VAR
  dwCopy := dwData;
  fb(xExecute := xExecute, xAbort := xAbort, usiCom := usiCom, uiDevice := uiDevice,
     wIndex := wIndex, bySubindex := bySubindex, udiTimeOut := udiTimeOut,
     pBuffer := ADR(dwCopy), szSize := USINT_TO_UDINT(usiDataLength), eMode := ETC_CO_EXPEDITED);
  xDone := fb.xDone;
  xBusy := fb.xBusy;
  xError := fb.xError;
  eError := fb.eError;
  udiSdoAbort := fb.udiSdoAbort;
END_FUNCTION_BLOCK
