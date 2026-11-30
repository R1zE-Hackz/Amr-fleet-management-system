V62/V58 RETURN + BATTERY TELEMETRY

This package intentionally excludes the OpenPLC project/XML. Use the separately saved Hospital_AMR_PLC_V62_FINAL_RETURN.xml.

Runtime:
  runtime/commands/AMR_1.json
  runtime/commands/AMR_2.json
  runtime/commands/AMR_3.json
  runtime/commands/session.json
  runtime/states/AMR_1.json
  runtime/states/AMR_2.json
  runtime/states/AMR_3.json

Webots AMR state JSON uses battery_pct. The HMI maps that value into its live battery display.

Return flow:
  DELIVERED/LOW_BATTERY
      -> AMR_RETURN_REQ
      -> PLC AMR_RETURN
      -> V58 RETURN command
      -> RETURNING
      -> HOME
      -> STANDBY

HMI sequence intentionally contains no ACK step.
