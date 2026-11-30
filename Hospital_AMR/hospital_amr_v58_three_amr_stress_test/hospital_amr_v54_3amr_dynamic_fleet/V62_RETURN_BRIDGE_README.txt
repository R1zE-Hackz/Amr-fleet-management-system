HOSPITAL AMR V58 + OPENPLC V62 RETURN BRIDGE
===============================================

This package is based directly on the uploaded V58 project.

CHANGES
-------
1. Replaced controllers/plc_brain/plc_brain.py with a dependency-free
   OpenPLC Modbus TCP bridge.
2. Removed the V58 hard-coded stress-test JOB_QUEUE and Webots-side dispatcher.
3. Preserved the existing AMR controller, A* navigation, return planner,
   battery/load simulation, dynamic AMR avoidance, department behavior,
   and ICU -> Pathology mission implementation.
4. Added the V62 return handshake:
      8215 AMR1_RETURN_REQ
      8216 AMR2_RETURN_REQ
      8217 AMR3_RETURN_REQ
      8218 AMR1_HOME
      8219 AMR2_HOME
      8220 AMR3_HOME
      QX0.4/QX0.5/QX0.6 = Modbus coils 5/6/7 for AMR1/2/3 RETURN
5. Bridge only executes RETURN after the corresponding OpenPLC RETURN
   output rises. It does not autonomously decide to return.
6. Bridge recovers mission bookkeeping after a restart so a DELIVERED
   AMR does not lose its return handshake.

V62 REQUEST/OUTPUT MAP USED
---------------------------
8202 ICU_REQ
8203 WARD_REQ
8204 PATH_REQ
8209 AMR1_AVAIL
8210 AMR2_AVAIL
8211 AMR3_AVAIL
8212 ICU_BUSY
8213 WARD_BUSY
8214 PATH_BUSY
8215 AMR1_RETURN_REQ
8216 AMR2_RETURN_REQ
8217 AMR3_RETURN_REQ
8218 AMR1_HOME
8219 AMR2_HOME
8220 AMR3_HOME

PLC outputs:
1  PLC_ESTOP
2  AMR1_DISPATCH
3  AMR2_DISPATCH
4  AMR3_DISPATCH
5  AMR1_RETURN
6  AMR2_RETURN
7  AMR3_RETURN

IMPORTANT
---------
This V58 package is intended to be used with the
Hospital_AMR_PLC_V62_FINAL_RETURN.xml PLC project. Do not test the
return outputs against the old PLC file because the old PLC does not
contain the return handshake variables.

TEST ORDER
----------
1. Load/build the FINAL_RETURN PLC XML in OpenPLC.
2. Start OpenPLC Runtime on 127.0.0.1:502.
3. Open the Webots world from this package.
4. Confirm all three AMRs remain stationary at startup.
5. Submit one ICU request from the existing HMI.
6. Confirm an AMR reaches ICU and enters DELIVERED.
7. Confirm the bridge raises that AMR's RETURN_REQ.
8. Confirm OpenPLC raises that AMR's RETURN output.
9. Confirm the bridge writes RETURN and the AMR reaches HOME.
10. Confirm HOME feedback becomes true and availability returns.

No HMI changes are included in this package.
