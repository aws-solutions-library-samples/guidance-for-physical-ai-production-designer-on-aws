(*
 * FB_PlcRobot - Implementation
 * Reads the robot status from stIn, writes the commands to stOut.
 *)

IF NOT bEnable THEN
    FOR _i := 0 TO 31 DO
        stOut.aPlcOut[_i] := BYTE#0;
    END_FOR
    FOR _i := 0 TO 7 DO
        stOut.abySafeOut[_i] := BYTE#0;
    END_FOR
    _eState := E_RobotState.RS_OFF;
    _eLastState := E_RobotState.RS_OFF;
    _bJobPending := FALSE;
    eState := _eState;
    eError := E_CellError.ERR_NONE;
    bIdle := FALSE;
    bBusy := FALSE;
    bJobActive := FALSE;
    bJobDone := FALSE;
    bError := FALSE;
    wLastStep := WORD#0;
    RETURN;
END_IF

(* ============================================================================
   DECODE ROBOT STATUS (robot -> PLC)
   ============================================================================ *)

(* The job state of the scan we start in (the global transitions below may change it); the
   techpkg decode needs it for the "occupied" term. *)
_bInJob := (_eState = E_RobotState.RS_JOB_WAIT_READY) OR (_eState = E_RobotState.RS_JOB_SEND)
           OR (_eState = E_RobotState.RS_JOB_START) OR (_eState = E_RobotState.RS_JOB_WAIT_RUNNING)
           OR (_eState = E_RobotState.RS_JOB_RUNNING);

IF GVL_Cell.PROFILE_TECHPKG THEN
    (* ---- tech package signal map (status bits addressed by $OUT index) ---- *)
    _nIdx := GVL_Cell.TP_READY_OUT;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    bRobotReady := (SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1;

    _nIdx := GVL_Cell.TP_AUTO_OUT;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    bModeExt := (SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1;

    _nIdx := GVL_Cell.TP_PF0_OUT;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    bAtHome := (SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1;

    _nIdx := GVL_Cell.TP_END_OUT;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    _bFolgeEnd := (SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1;
    bProgFinished := _bFolgeEnd;

    (* A10 (RK100: user_saf and em_stop group) is the drive / safety-circuit feedback; A9
       (Bereit) drops while a Folge runs, so it is only used for the job handshake. *)
    _nIdx := GVL_Cell.TP_RK100_OUT;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    _bTmp := (SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1;
    bDrivesOn := _bTmp;
    _nIdx := GVL_Cell.TP_ESTOP_OUT;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    bSafetyOK := _bTmp AND ((SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1)
                 AND stIn.abySafeIn[0].0 AND stIn.abySafeIn[1].4;

    (* Echo: PRG_NR_REFL A1-8 *)
    wActiveJob := BYTE_TO_WORD(stIn.aPlcIn[0]);
    bJobAck := (wActiveJob <> WORD#0) AND (wActiveJob = _wJob);

    (* Op index: P_PktNr_SPS, 16 bits little-endian from TP_STEP_OUT *)
    _nB := (GVL_Cell.TP_STEP_OUT - 1) / 8;
    wStep := BYTE_TO_WORD(stIn.aPlcIn[_nB]) OR SHL(BYTE_TO_WORD(stIn.aPlcIn[_nB + 1]), 8);

    (* Error code: TP_FEH_BIN_A, 8 bits *)
    _nB := (GVL_Cell.TP_ERR_OUT - 1) / 8;
    wRobotErrorCode := BYTE_TO_WORD(stIn.aPlcIn[_nB]);
    bRobotError := wRobotErrorCode <> WORD#0;

    (* REQUEST bit z = A(80+n) OR NOT A(40+n): requesting, or inside ("occupied"). The
       release is A(40+n) going TRUE again, which drops the bit. The "occupied" term counts
       only while this driver has a job: an all-zero frame (robot not connected yet, PROFINET
       down) would otherwise read as "inside every interlock". *)
    dwZoneReq := DWORD#0;
    FOR _z := 1 TO GVL_Cell.N_ZONES DO
        _n := GVL_Cell.anInterlock[(nRobot - 1) * GVL_Cell.N_ZONES + _z];
        IF (_n >= 1) AND (_n <= 16) THEN
            _nIdx := GVL_Cell.TP_REQ_OUT + _n - 1;
            _nB := (_nIdx - 1) / 8;
            _nBit := (_nIdx - 1) MOD 8;
            _bTmp := (SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1;
            _nIdx := GVL_Cell.TP_REL_OUT + _n - 1;
            _nB := (_nIdx - 1) / 8;
            _nBit := (_nIdx - 1) MOD 8;
            IF _bTmp OR (_bInJob AND ((SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#0)) THEN
                dwZoneReq := dwZoneReq OR SHL(DWORD#1, _z - 1);
            END_IF
        END_IF
    END_FOR

    (* No ProgRunning bit: the Folge runs while its number is echoed and the robot is neither
       at its home point nor reporting the Folge end. *)
    bProgRunning := (wActiveJob <> WORD#0) AND (wActiveJob = _wJob) AND NOT bAtHome
                    AND NOT _bFolgeEnd;
ELSE
    (* Status word byte 0 / 1 *)
    bDrivesOn     := stIn.aPlcIn[0].0;
    bProgRunning  := stIn.aPlcIn[0].1;
    bAtHome       := stIn.aPlcIn[0].2;
    bModeExt      := stIn.aPlcIn[0].4;
    bRobotReady   := stIn.aPlcIn[0].5;
    bRobotError   := stIn.aPlcIn[0].6;
    bProgFinished := stIn.aPlcIn[1].2;
    bJobAck       := stIn.aPlcIn[1].3;

    (* Echoed job number from bytes 2-3 (or byte 2 only) *)
    IF GVL_Cell.JOB_NUMBER_BYTE THEN
        wActiveJob := BYTE_TO_WORD(stIn.aPlcIn[2]);
    ELSE
        wActiveJob := BYTE_TO_WORD(stIn.aPlcIn[2])
                      OR SHL(BYTE_TO_WORD(stIn.aPlcIn[3]), 8);
    END_IF

    (* Op index (WORD LE) and zone REQUEST (DWORD LE) *)
    wStep := BYTE_TO_WORD(stIn.aPlcIn[GVL_Cell.STEP_BYTE])
             OR SHL(BYTE_TO_WORD(stIn.aPlcIn[GVL_Cell.STEP_BYTE + 1]), 8);

    dwZoneReq := BYTE_TO_DWORD(stIn.aPlcIn[GVL_Cell.REQ_BYTE])
                 OR SHL(BYTE_TO_DWORD(stIn.aPlcIn[GVL_Cell.REQ_BYTE + 1]), 8)
                 OR SHL(BYTE_TO_DWORD(stIn.aPlcIn[GVL_Cell.REQ_BYTE + 2]), 16)
                 OR SHL(BYTE_TO_DWORD(stIn.aPlcIn[GVL_Cell.REQ_BYTE + 3]), 24);

    (* Error code from bytes 10-11 *)
    wRobotErrorCode := BYTE_TO_WORD(stIn.aPlcIn[10])
                       OR SHL(BYTE_TO_WORD(stIn.aPlcIn[11]), 8);

    (* Safety status: SafeIn0.0 drives OK, SafeIn1.4 E-Stop OK *)
    bSafetyOK := stIn.abySafeIn[0].0 AND stIn.abySafeIn[1].4;
END_IF

(* SIMULATION ONLY (bt2plc [[robot]] safety_bypass -> GVL_Cell.abSafetyBypass, e.g. a KUKA virtual controller whose FDIO64
   slot carries no F-data to this non-safety controller): the slot-1 bits are not required. The
   techpkg drive / E-stop status bits still count. *)
IF (nRobot >= 1) AND (nRobot <= GVL_Cell.N_ROBOTS) AND GVL_Cell.abSafetyBypass[nRobot] THEN
    IF GVL_Cell.PROFILE_TECHPKG THEN
        _nIdx := GVL_Cell.TP_ESTOP_OUT;
        _nB := (_nIdx - 1) / 8;
        _nBit := (_nIdx - 1) MOD 8;
        bSafetyOK := bDrivesOn AND ((SHR(BYTE_TO_WORD(stIn.aPlcIn[_nB]), _nBit) AND WORD#1) = WORD#1);
    ELSE
        bSafetyOK := TRUE;
    END_IF
END_IF

(* ============================================================================
   EDGES
   ============================================================================ *)
_rtrigJob(CLK := bCmdJob);
_rtrigReset(CLK := bCmdReset);
IF _rtrigJob.Q THEN
    _bJobPending := TRUE;
END_IF
IF NOT bCmdJob THEN
    _bJobPending := FALSE;
END_IF

(* ============================================================================
   GLOBAL TRANSITIONS
   ============================================================================ *)
_bInJob := (_eState = E_RobotState.RS_JOB_WAIT_READY) OR (_eState = E_RobotState.RS_JOB_SEND)
           OR (_eState = E_RobotState.RS_JOB_START) OR (_eState = E_RobotState.RS_JOB_WAIT_RUNNING)
           OR (_eState = E_RobotState.RS_JOB_RUNNING);
_bUp := _bInJob OR (_eState = E_RobotState.RS_IDLE);
_bNoJob := (_eState = E_RobotState.RS_OFF) OR (_eState = E_RobotState.RS_SAFETY_ENABLE)
           OR (_eState = E_RobotState.RS_DRIVES_ON) OR (_eState = E_RobotState.RS_MODE_EXT)
           OR (_eState = E_RobotState.RS_IDLE);

IF _bInJob AND bCmdStop THEN
    _eState := E_RobotState.RS_STOPPING;
ELSIF _bUp AND bRobotError THEN
    eError := E_CellError.ERR_ROBOT_ERROR;
    _eState := E_RobotState.RS_ERROR;
ELSIF _bUp AND NOT bSafetyOK THEN
    eError := E_CellError.ERR_SAFETY_LOST;
    _eState := E_RobotState.RS_ERROR;
ELSIF _bUp AND NOT bDrivesOn THEN
    eError := E_CellError.ERR_DRIVES_LOST;
    _eState := E_RobotState.RS_ERROR;
ELSIF _bNoJob AND bProgRunning AND NOT GVL_Cell.PROFILE_TECHPKG THEN
    (* a program runs that this driver did not start (head restart / download, manual
       start): RS_ERROR holds Stop + Cancel while ProgRunning *)
    eError := E_CellError.ERR_UNEXPECTED_RUN;
    _eState := E_RobotState.RS_ERROR;
END_IF

(* ============================================================================
   STATE TIMER (after the global transitions: a new state always starts with
   fresh timers, also when it was entered by a global transition this scan)
   ============================================================================ *)
IF _eState <> _eLastState THEN
    _tonStep(IN := FALSE);
    _tonPulse(IN := FALSE);
    _tonStopDebounce(IN := FALSE);
    _eLastState := _eState;
END_IF
IF _eState = E_RobotState.RS_STOPPING THEN
    _tStepLimit := GVL_Cell.T_ABORT_LIMIT;
ELSIF _eState = E_RobotState.RS_SAFETY_ENABLE THEN
    _tStepLimit := GVL_Cell.T_BRINGUP_LIMIT;    (* PROFINET / PROFIsafe connection set-up *)
ELSE
    _tStepLimit := GVL_Cell.T_HANDSHAKE;        (* drives / EXT and job handshakes *)
END_IF
_tonStep(IN := TRUE, PT := _tStepLimit);

(* ============================================================================
   STATE MACHINE
   ============================================================================ *)
CASE _eState OF

E_RobotState.RS_OFF:
    _bSafeEnable := FALSE;
    _bDrivesOnCmd := FALSE;
    _bExtCmd := FALSE;
    _bJobReqCmd := FALSE;
    _bStartCmd := FALSE;
    _bStopCmd := FALSE;
    _bCancelCmd := FALSE;
    _bResetCmd := FALSE;
    IF bPowerOn THEN
        _eState := E_RobotState.RS_SAFETY_ENABLE;
    END_IF

E_RobotState.RS_SAFETY_ENABLE:
    _bSafeEnable := TRUE;
    IF bSafetyOK THEN
        _eState := E_RobotState.RS_DRIVES_ON;
    ELSIF _tonStep.Q THEN
        eError := E_CellError.ERR_SAFETY_TIMEOUT;
        _eState := E_RobotState.RS_ERROR;
    END_IF

E_RobotState.RS_DRIVES_ON:
    _bDrivesOnCmd := TRUE;
    IF bDrivesOn THEN
        _eState := E_RobotState.RS_MODE_EXT;
    ELSIF _tonStep.Q THEN
        eError := E_CellError.ERR_DRIVES_TIMEOUT;
        _eState := E_RobotState.RS_ERROR;
    END_IF

E_RobotState.RS_MODE_EXT:
    _bExtCmd := TRUE;
    IF bModeExt THEN
        _eState := E_RobotState.RS_IDLE;
    ELSIF _tonStep.Q THEN
        eError := E_CellError.ERR_EXT_TIMEOUT;
        _eState := E_RobotState.RS_ERROR;
    END_IF

E_RobotState.RS_IDLE:
    _bJobReqCmd := FALSE;
    _bStartCmd := FALSE;
    _bStopCmd := FALSE;
    _bCancelCmd := FALSE;
    IF NOT bCmdJob THEN
        bJobDone := FALSE;
    END_IF
    IF NOT bPowerOn THEN
        _eState := E_RobotState.RS_OFF;
    ELSIF _bJobPending THEN
        _bJobPending := FALSE;
        _wJob := wJobNr;
        _bProdJob := bProdJob;
        bJobDone := FALSE;
        wLastStep := WORD#0;
        _eState := E_RobotState.RS_JOB_WAIT_READY;
    END_IF

E_RobotState.RS_JOB_WAIT_READY:
    _bJobReqCmd := FALSE;                   (* guarantees a rising edge in RS_JOB_SEND *)
    _bTpStarted := FALSE;
    IF GVL_Cell.PROFILE_TECHPKG THEN
        (* the robot waits at its home point with PRG_NR_REFL = 0 *)
        IF bRobotReady AND bAtHome AND (wActiveJob = WORD#0) THEN
            _eState := E_RobotState.RS_JOB_SEND;
        ELSIF _tonStep.Q THEN
            eError := E_CellError.ERR_NOT_READY;
            _eState := E_RobotState.RS_ERROR;
        END_IF
    ELSIF bRobotReady AND NOT bJobAck THEN
        _eState := E_RobotState.RS_JOB_SEND;
    ELSIF _tonStep.Q THEN
        eError := E_CellError.ERR_NOT_READY;
        _eState := E_RobotState.RS_ERROR;
    END_IF

E_RobotState.RS_JOB_SEND:
    _bJobReqCmd := TRUE;                    (* techpkg: PRG_NR is written in the encode section *)
    IF GVL_Cell.PROFILE_TECHPKG THEN
        (* the robot mirrors PRG_NR on A1-8 while it waits for the Folge start *)
        IF wActiveJob = _wJob THEN
            _eState := E_RobotState.RS_JOB_START;
        ELSIF _tonStep.Q THEN
            eError := E_CellError.ERR_ACK_TIMEOUT;
            _eState := E_RobotState.RS_ERROR;
        END_IF
    ELSIF bJobAck THEN
        _bJobReqCmd := FALSE;
        IF wActiveJob = _wJob THEN
            _eState := E_RobotState.RS_JOB_START;
        ELSE
            eError := E_CellError.ERR_ECHO_MISMATCH;
            _eState := E_RobotState.RS_ERROR;
        END_IF
    ELSIF _tonStep.Q THEN
        _bJobReqCmd := FALSE;
        eError := E_CellError.ERR_ACK_TIMEOUT;
        _eState := E_RobotState.RS_ERROR;
    END_IF

E_RobotState.RS_JOB_START:
    _bStartCmd := TRUE;
    IF GVL_Cell.PROFILE_TECHPKG THEN
        (* SRB stays a level until the robot leaves its home point (its cycle start clears PF0) *)
        _bJobReqCmd := TRUE;                (* keep PRG_NR *)
        IF NOT bAtHome THEN
            _bTpStarted := TRUE;
            _bStartCmd := FALSE;
            _eState := E_RobotState.RS_JOB_RUNNING;
        ELSIF _tonStep.Q THEN
            eError := E_CellError.ERR_START_TIMEOUT;
            _eState := E_RobotState.RS_ERROR;
        END_IF
    ELSE
        _bJobReqCmd := FALSE;
        _tonPulse(IN := TRUE, PT := GVL_Cell.T_START_PULSE);
        IF _tonPulse.Q THEN
            _bStartCmd := FALSE;
            _eState := E_RobotState.RS_JOB_WAIT_RUNNING;
        END_IF
    END_IF

E_RobotState.RS_JOB_WAIT_RUNNING:
    _bStartCmd := FALSE;
    IF bProgRunning THEN
        _eState := E_RobotState.RS_JOB_RUNNING;
    ELSIF bProgFinished THEN
        (* finished between two scans - the robot clears ProgFinished on job accept *)
        _eState := E_RobotState.RS_JOB_DONE;
    ELSIF _tonStep.Q THEN
        eError := E_CellError.ERR_START_TIMEOUT;
        _eState := E_RobotState.RS_ERROR;
    END_IF

E_RobotState.RS_JOB_RUNNING:
    (* no timeout here: per-op watchdogs in FB_Cell, HOME uses T_HOME_LIMIT *)
    IF GVL_Cell.PROFILE_TECHPKG THEN
        _bJobReqCmd := TRUE;                (* keep PRG_NR until the Folge end *)
        IF _bFolgeEnd THEN
            _eState := E_RobotState.RS_JOB_DONE;
        END_IF
    ELSE
        (* ProgRunning low without ProgFinished is a stop only when it lasts T_STOP_DEBOUNCE:
           the robot writes the two bits to its outputs one after the other (KRL submit), so a
           bus frame taken between them shows both low for one cycle at a normal Folge end. *)
        _tonStopDebounce(IN := NOT bProgRunning AND NOT bProgFinished, PT := GVL_Cell.T_STOP_DEBOUNCE);
        IF bProgFinished AND NOT bProgRunning THEN
            _eState := E_RobotState.RS_JOB_DONE;
        ELSIF _tonStopDebounce.Q THEN
            eError := E_CellError.ERR_ROBOT_STOPPED;
            _eState := E_RobotState.RS_ERROR;
        END_IF
    END_IF

E_RobotState.RS_JOB_DONE:
    IF GVL_Cell.PROFILE_TECHPKG THEN
        (* clear PRG_NR, then wait for the Folge end (A14) to fall before the next job *)
        _bJobReqCmd := FALSE;
        IF NOT _bFolgeEnd THEN
            bJobDone := TRUE;
            _eState := E_RobotState.RS_IDLE;
        ELSIF _tonStep.Q THEN
            eError := E_CellError.ERR_HANDSHAKE;
            _eState := E_RobotState.RS_ERROR;
        END_IF
    ELSE
        bJobDone := TRUE;
        _eState := E_RobotState.RS_IDLE;
    END_IF

E_RobotState.RS_STOPPING:
    _bJobReqCmd := FALSE;                   (* techpkg: clears PRG_NR; FB_Cell withdraws the grants
                                               and partner releases, which stops the robot on
                                               its path through its own driving condition *)
    _bStartCmd := FALSE;
    _bStopCmd := TRUE;
    _bCancelCmd := TRUE;
    IF GVL_Cell.PROFILE_TECHPKG THEN
        _bDrivesOnCmd := FALSE;             (* no Stop/Cancel bits in the tech package: drop the drives *)
    END_IF
    _tonPulse(IN := TRUE, PT := GVL_Cell.T_STOP_PULSE);
    IF _tonPulse.Q AND NOT bProgRunning THEN
        _bStopCmd := FALSE;
        _bCancelCmd := FALSE;
        _eState := E_RobotState.RS_IDLE;
    ELSIF _tonStep.Q THEN
        (* keep Stop + Cancel: RS_ERROR holds them while ProgRunning *)
        eError := E_CellError.ERR_STOP_TIMEOUT;
        _eState := E_RobotState.RS_ERROR;
    END_IF

E_RobotState.RS_ERROR:
    _bJobReqCmd := FALSE;
    _bStartCmd := FALSE;
    _bStopCmd := bProgRunning;              (* never drop Stop while the robot still runs *)
    _bCancelCmd := bProgRunning;
    _bResetCmd := FALSE;
    IF _rtrigReset.Q THEN
        _eState := E_RobotState.RS_RESET;
    END_IF

E_RobotState.RS_RESET:
    _bStopCmd := bProgRunning;
    _bCancelCmd := bProgRunning;
    (* DrivesOn low while Reset is held: a KUKA controller switches the drives on only at a rising edge of
       $DRIVES_ON after the messages are acknowledged ($CONF_MESS), so RS_DRIVES_ON must raise it again *)
    _bDrivesOnCmd := FALSE;
    _bResetCmd := TRUE;                     (* held >= 500 ms - robot requirement *)
    _tonPulse(IN := TRUE, PT := GVL_Cell.T_RESET_PULSE);
    IF NOT bCmdReset THEN
        (* reset withdrawn by the cell (operator stop): Reset low, error kept *)
        _bResetCmd := FALSE;
        _eState := E_RobotState.RS_ERROR;
    ELSIF _tonPulse.Q THEN
        _bResetCmd := FALSE;
        IF bProgRunning THEN
            (* never leave the error with a running program: RS_ERROR keeps Stop + Cancel *)
            eError := E_CellError.ERR_STOP_TIMEOUT;
            _eState := E_RobotState.RS_ERROR;
        ELSIF NOT bRobotError THEN
            eError := E_CellError.ERR_NONE;
            _eState := E_RobotState.RS_SAFETY_ENABLE;
        ELSE
            eError := E_CellError.ERR_RESET_FAILED;
            _eState := E_RobotState.RS_ERROR;
        END_IF
    END_IF

END_CASE

(* ============================================================================
   JOB STATUS
   ============================================================================ *)
_bInJob := (_eState = E_RobotState.RS_JOB_WAIT_READY) OR (_eState = E_RobotState.RS_JOB_SEND)
           OR (_eState = E_RobotState.RS_JOB_START) OR (_eState = E_RobotState.RS_JOB_WAIT_RUNNING)
           OR (_eState = E_RobotState.RS_JOB_RUNNING);
bJobActive := bProgRunning AND ((_eState = E_RobotState.RS_JOB_START)
              OR (_eState = E_RobotState.RS_JOB_WAIT_RUNNING) OR (_eState = E_RobotState.RS_JOB_RUNNING));

(* Latched max op index of the running production job (step 0 = between jobs) *)
IF bJobActive AND _bProdJob AND (wStep > wLastStep) THEN
    wLastStep := wStep;
END_IF

(* ============================================================================
   ENCODE COMMANDS (PLC -> robot)
   ============================================================================ *)
IF GVL_Cell.PROFILE_TECHPKG THEN
    (* ---- tech package commands: PRG_NR A1-8, SRB, drives, acknowledge ---- *)
    FOR _i := 0 TO 31 DO
        stOut.aPlcOut[_i] := BYTE#0;
    END_FOR
    (* PRG_NR only from RS_JOB_SEND on: in RS_JOB_WAIT_READY the robot must still echo 0
       (it picks the number up through cell.src as soon as it is written). *)
    IF _bJobReqCmd THEN
        stOut.aPlcOut[0] := WORD_TO_BYTE(_wJob AND WORD#16#FF);
    END_IF
    _nIdx := GVL_Cell.TP_SRB_IN;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    IF _bStartCmd THEN
        _wTmp := BYTE_TO_WORD(stOut.aPlcOut[_nB]) OR SHL(WORD#1, _nBit);
        stOut.aPlcOut[_nB] := WORD_TO_BYTE(_wTmp);
    END_IF
    _nIdx := GVL_Cell.TP_DRIVES_IN;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    IF _bDrivesOnCmd THEN
        _wTmp := BYTE_TO_WORD(stOut.aPlcOut[_nB]) OR SHL(WORD#1, _nBit);
        stOut.aPlcOut[_nB] := WORD_TO_BYTE(_wTmp);
    END_IF
    _nIdx := GVL_Cell.TP_RESET_IN;
    _nB := (_nIdx - 1) / 8;
    _nBit := (_nIdx - 1) MOD 8;
    IF _bResetCmd THEN
        _wTmp := BYTE_TO_WORD(stOut.aPlcOut[_nB]) OR SHL(WORD#1, _nBit);
        stOut.aPlcOut[_nB] := WORD_TO_BYTE(_wTmp);
    END_IF
    (* PLAN_ID on a free telegram byte pair, only with the production job (0 = no check) *)
    IF (GVL_Cell.PLAN_ID_BYTE > 0) AND _bInJob AND _bProdJob THEN
        stOut.aPlcOut[GVL_Cell.PLAN_ID_BYTE]     := WORD_TO_BYTE(GVL_Cell.PLAN_ID AND WORD#16#FF);
        stOut.aPlcOut[GVL_Cell.PLAN_ID_BYTE + 1] := WORD_TO_BYTE(SHR(GVL_Cell.PLAN_ID, 8) AND WORD#16#FF);
    END_IF
    (* The interlock grants E(80+n) and partner releases E(40+n) are written by FB_Cell. *)
ELSE
stOut.aPlcOut[0].0 := _bDrivesOnCmd;
stOut.aPlcOut[0].1 := _bStartCmd;
stOut.aPlcOut[0].2 := _bStopCmd;
stOut.aPlcOut[0].3 := _bCancelCmd;
stOut.aPlcOut[0].4 := _bExtCmd;
stOut.aPlcOut[0].5 := _bResetCmd;
stOut.aPlcOut[0].6 := FALSE;               (* homing uses HOME_FOLGE, not HomeRequest *)
(* MoveEnable: held in every state but RS_OFF, also through a reset (DrivesOn drops there for the
   $DRIVES_ON edge). A KUKA KSS 9.2 maps $MOVE_ENABLE to it: it refuses EXT with $MOVE_ENABLE on the
   always-TRUE $IN[1025] (M_249), and a motion enable that dropped with DrivesOn needs a new
   acknowledgement (M_1210) before the drives come on. The robot simulator ignores this bit. *)
stOut.aPlcOut[0].7 := _eState <> E_RobotState.RS_OFF;
stOut.aPlcOut[1].0 := _bJobReqCmd;

(* Job number, bytes 2-3 (or byte 2 only) *)
IF _bInJob THEN
    stOut.aPlcOut[2] := WORD_TO_BYTE(_wJob AND WORD#16#FF);
    IF GVL_Cell.JOB_NUMBER_BYTE THEN
        stOut.aPlcOut[3] := BYTE#0;
    ELSE
        stOut.aPlcOut[3] := WORD_TO_BYTE(SHR(_wJob, 8) AND WORD#16#FF);
    END_IF
ELSE
    stOut.aPlcOut[2] := BYTE#0;
    stOut.aPlcOut[3] := BYTE#0;
END_IF

(* PLAN_ID, only with the production job *)
IF _bInJob AND _bProdJob THEN
    stOut.aPlcOut[GVL_Cell.PLAN_ID_BYTE]     := WORD_TO_BYTE(GVL_Cell.PLAN_ID AND WORD#16#FF);
    stOut.aPlcOut[GVL_Cell.PLAN_ID_BYTE + 1] := WORD_TO_BYTE(SHR(GVL_Cell.PLAN_ID, 8) AND WORD#16#FF);
ELSE
    stOut.aPlcOut[GVL_Cell.PLAN_ID_BYTE]     := BYTE#0;
    stOut.aPlcOut[GVL_Cell.PLAN_ID_BYTE + 1] := BYTE#0;
END_IF

(* GRANT bytes: encoded by FB_Cell after FB_ZoneArbiter *)
stOut.aPlcOut[GVL_Cell.GRANT_BYTE]     := BYTE#0;
stOut.aPlcOut[GVL_Cell.GRANT_BYTE + 1] := BYTE#0;
stOut.aPlcOut[GVL_Cell.GRANT_BYTE + 2] := BYTE#0;
stOut.aPlcOut[GVL_Cell.GRANT_BYTE + 3] := BYTE#0;
END_IF

(* Safe outputs *)
IF _bSafeEnable THEN
    stOut.abySafeOut[0] := BYTE#16#01;      (* drive enable *)
    stOut.abySafeOut[1] := BYTE#16#0F;      (* zones 1-4 enable *)
ELSE
    stOut.abySafeOut[0] := BYTE#0;
    stOut.abySafeOut[1] := BYTE#0;
END_IF

(* ============================================================================
   PUBLISH
   ============================================================================ *)
eState := _eState;
bIdle  := (_eState = E_RobotState.RS_IDLE);
bBusy  := _bInJob OR (_eState = E_RobotState.RS_STOPPING) OR (_eState = E_RobotState.RS_RESET);
bError := (_eState = E_RobotState.RS_ERROR) OR (_eState = E_RobotState.RS_RESET);
