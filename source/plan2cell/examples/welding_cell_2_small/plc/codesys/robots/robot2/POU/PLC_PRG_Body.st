(* ============================================================================
   INPUTS: copy the head PLC commands into the local images
   ============================================================================ *)
aPlcOutputData := GVL_IO.aPlcOutputData;
abySafeOut[0] := GVL_IO.bySafeOut0;
abySafeOut[1] := GVL_IO.bySafeOut1;
abySafeOut[2] := GVL_IO.bySafeOut2;
abySafeOut[3] := GVL_IO.bySafeOut3;
abySafeOut[4] := GVL_IO.bySafeOut4;
abySafeOut[5] := GVL_IO.bySafeOut5;
abySafeOut[6] := GVL_IO.bySafeOut6;
abySafeOut[7] := GVL_IO.bySafeOut7;


(* ============================================================================
   SIMULATION
   ============================================================================ *)

(* --- Call PROFIsafe simulator (Slot 1) --- *)
fbSafetySimulator(
    bEnable         := bSimulatorEnable,
    dwF_Source_Add  := dwF_Source_Add,
    dwF_Dest_Add    := dwF_Dest_Add,
    tF_WD_Time      := tF_WD_Time,
    abySafeOut      := abySafeOut,
    bCommOK         => bSafeCommOK
);

(* --- Call PLC simulator (Slot 2) with the program player --- *)
fbPlcSimulator(
    bEnable         := bSimulatorEnable,
    wRobotID        := GVL_Program.ROBOT_INDEX,
    aPlcOutputData := aPlcOutputData,
    abySafeOut      := abySafeOut,
    rDt             := GVL_Program.R_TASK_S,
    bActive         => bSimActive,
    eCurrentMode    => eMode,
    eProgramState   => eProgState,
    bSafetyOK       => bSafetyHealthy
);
aPlcInputData := fbPlcSimulator.aPlcInputData;
abySafeIn := fbPlcSimulator.abySafeIn;
wActiveJob := fbPlcSimulator.wActiveJob;
wCurrentStep := fbPlcSimulator.wCurrentStep;
dwRequest := fbPlcSimulator.dwRequest;
dwGrant := fbPlcSimulator.dwGrant;
ePlayerState := fbPlcSimulator.ePlayerState;

(* --- Joint angles from the player -> PLC Option area (bytes 16-27, big-endian) --- *)
fbJointEncoder(
    rA1_deg         := fbPlcSimulator.rA1_deg,
    rA2_deg         := fbPlcSimulator.rA2_deg,
    rA3_deg         := fbPlcSimulator.rA3_deg,
    rA4_deg         := fbPlcSimulator.rA4_deg,
    rA5_deg         := fbPlcSimulator.rA5_deg,
    rA6_deg         := fbPlcSimulator.rA6_deg
);
FOR _i := 0 TO 11 DO
    aPlcInputData[16 + _i] := fbJointEncoder.abyOption[_i];
END_FOR

(* Monitor: decode back for quick verification in debug view *)
rMonitor_A1_deg := INT_TO_REAL(fbJointEncoder.iA1_count) * 0.02;
rMonitor_A2_deg := INT_TO_REAL(fbJointEncoder.iA2_count) * 0.02;
rMonitor_A3_deg := INT_TO_REAL(fbJointEncoder.iA3_count) * 0.02;
rMonitor_A4_deg := INT_TO_REAL(fbJointEncoder.iA4_count) * 0.02;
rMonitor_A5_deg := INT_TO_REAL(fbJointEncoder.iA5_count) * 0.02;
rMonitor_A6_deg := INT_TO_REAL(fbJointEncoder.iA6_count) * 0.02;

(* --- Debug: Error injection --- *)
(* Set bTest_InjectError := TRUE in online/debug view to simulate a robot error *)
IF bTest_InjectError THEN
    aPlcInputData[0] := aPlcInputData[0] OR BYTE#16#40;   (* Set bit 6 = Error *)
    aPlcInputData[10] := WORD_TO_BYTE(wTest_ErrorCode AND WORD#16#FF);
    aPlcInputData[11] := WORD_TO_BYTE(SHR(wTest_ErrorCode, 8));
END_IF

IF bTest_InjectSafetyFault THEN
    abySafeIn[2] := abySafeIn[2] OR BYTE#16#80;     (* Set bit 7 = Fault *)
    abySafeIn[0] := abySafeIn[0] AND BYTE#16#FE;    (* Clear bit 0 = Drives NOT OK *)
END_IF


(* ============================================================================
   OUTPUTS: write the robot status back to GVL_IO (whole array / scalars)
   ============================================================================ *)
GVL_IO.aPlcInputData := aPlcInputData;
GVL_IO.bySafeIn0 := abySafeIn[0];
GVL_IO.bySafeIn1 := abySafeIn[1];
GVL_IO.bySafeIn2 := abySafeIn[2];
GVL_IO.bySafeIn3 := abySafeIn[3];
GVL_IO.bySafeIn4 := abySafeIn[4];
GVL_IO.bySafeIn5 := abySafeIn[5];
GVL_IO.bySafeIn6 := abySafeIn[6];
GVL_IO.bySafeIn7 := abySafeIn[7];
