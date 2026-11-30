# Hospital AMR V58 — Three-AMR Fleet Stress Test

This build extends V57 into a deliberate fleet-load test. All three AMRs are dispatched at the beginning:

1. **AMR_1 → General Ward** with routine medical supplies.
2. **AMR_2 → Pathology** with lab consumables.
3. **AMR_3 → ICU → pickup blood sample → Pathology → return to base.**

The three robots therefore operate simultaneously instead of demonstrating a single mission.

## What this tests

- Three-AMR simultaneous operation.
- One-at-a-time depot launch interlock.
- Dynamic AMR-to-AMR clearance/right-of-way.
- Department occupancy locks.
- FIFO queueing once departments become available.
- Inter-department routing (ICU → Pathology) while another AMR may already be working at Pathology.
- Automatic return and fleet reuse.
- Additional queued missions after the first three are busy.

The project still uses the V54/V57 destination-based A* architecture and the existing hospital world. No Antigravity/APF architecture has been introduced.

Run in Webots with `worlds/hospital_world_v25.wbt`.
