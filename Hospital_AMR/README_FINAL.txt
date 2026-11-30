HOSPITAL AMR - FINAL ONE-LAST PACKAGE

BASELINE
- Rebuilt from the known-good V66.6 dynamic-fleet project rather than stacking V66.7-V66.14 controller changes.

INCLUDED
- Webots V58 three-AMR project and hospital_world_v25.wbt
- OpenPLC V66.2 full ladder XML (same working PLC package)
- HMI with quick requests, FROM/TO destination picker, recharge telemetry and E-STOP

FINAL FIXES
1. Dynamic fleet: any AMR can fulfil any request.
2. If AMR1 and AMR2 are busy, AMR3 can take a new request immediately.
3. Destination occupancy lock: only one AMR may be travelling to/at a destination; RETURNING releases the destination.
4. Highest-battery eligible AMR is selected first; CHARGING AMRs are eligible when battery is above the dispatch minimum.
5. Automatic charging begins immediately when an AMR reaches its home pad.
6. Charging rate is 1 percentage point per second.
7. FROM/TO missions are supported, including ICU -> Pathology blood-sample mission.
8. Collision guard uses live AMR pose, ignores parked home-pad AMRs as moving blockers, deterministic right-of-way, and a short retreat to break deadlocks. No cross-controller reservation lock is used.
9. HMI E-STOP is latched and directly issues session-valid STOP commands; bridge also honors the latch.
10. Runtime folders are clean on first launch; no stale requests/commands are packaged.

START
1. Load the included OpenPLC XML (or your already-working identical PLC project) and run OpenPLC on 127.0.0.1:502.
2. Run HMI/START_WEBOTS.bat to open hospital_world_v25.wbt.
3. In Hospital_AMR_HMI_V62_RETURN_LIVE run: node server.js
4. Open http://127.0.0.1:3000

IMPORTANT
- Do not mix controllers or runtime folders from older V66 packages.
- Do not modify the PLC ladder for these Webots/HMI fixes.
