# Hospital AMR HMI V62 — RETURN + LIVE WEBOTS

This package is the HMI revision for the current OpenPLC V62 + Webots V58 return integration.

## Architecture
Browser HMI -> Node.js bridge :3000 -> OpenPLC Modbus TCP :502
Webots V58 writes runtime/states/AMR_X.json; this HMI bridge reads those files and displays live telemetry.

## Start
1. Keep OpenPLC Runtime V4 running and PLC in RUNNING.
2. Start Webots V58 using the fixed V62 return integration package.
3. Extract this HMI package.
4. If HMI and Webots project folders are side-by-side, the default Webots state path should resolve automatically.
5. Otherwise set the PowerShell environment variable before starting the server:
   `$env:WEBOTS_STATE_DIR='C:\path\to\hospital_amr_v54_3amr_dynamic_fleet\runtime\states'`
6. Run `node server.js`.
7. Open `http://127.0.0.1:3000`.

## Current request controls
- REQUEST ICU DELIVERY -> ICU_REQUEST (8202)
- REQUEST WARD DELIVERY -> WARD_REQUEST (8203)
- REQUEST PATHOLOGY DELIVERY -> LAB_REQUEST (8204)

The HMI does not manually fake AMR availability. Availability is reported by the Webots bridge.

## Return integration displayed
- AMR1/2/3 RETURN outputs (5/6/7)
- AMR1/2/3 RETURN_REQ (8215/8216/8217)
- AMR1/2/3 HOME (8218/8219/8220)
- live Webots state, destination, position, battery, payload

The generic FROM -> TO mission selector is intentionally not added in this revision; that comes after the return loop is verified.
