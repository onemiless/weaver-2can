from pathlib import Path


root = Path(__file__).resolve().parents[1]
dashboard = (root / "dashboard_source.html").read_text()

for required in [
    "/api/nag/h-profile/stats", "homeModeHWarn", "nagModeHWarn",
    "turnIntent", "/api/turn/stats", "向左 · 原始值 2", "向右 · 原始值 3",
    "panelRoad238", "road238Raw", "road238Country",
    "blindSpotLeft", "blindSpotRight", "1 级 · 原始值 1", "2 级 · 原始值 2",
    "ISA Suppression", "isaSuppressionToggle", "/api/isa-suppression/config",
    "driverMonitoringToggle", "/api/driver-monitoring/config",
    "Visual Speed Control", "/api/vision-control/stats",
]:
    assert required in dashboard, f"missing promoted dashboard contract: {required}"

for removed in [
    "panelUlc", "panelPedalMap", "/api/ulc/stats", "blinkTxMode", "/api/blinkA/",
    "/api/lab/auto-lane-change/", "autoLc293SettingsToggle", "/api/auto-lane-change/",
    "blinkIntent", "tlsscForceToggle", "/api/r79/", "panelR79", "R79 bit18",
    "panelLabLaneGraph", "panelLabParkedInjection", "panelLabCanARx", "panelLabUlcMonitor",
    "/api/lab/ulc-monitor/",
    "panelLabAcc", "labUlcSpeed", "labUlcNoConfirmBus",
    "panelLabTlsscGreen", "/api/lab3f8/", "/api/nag-human-lab/",
    "panelLabBlinkerTx", "/api/lab/blinker-tx/",
    "tsl9ScrollAssistWrap",
    "panelApRightScroll", "/api/ap-right-scroll",
    "ACC Follow Distance", "TLSSC Green-Light Experiment",
    "nagDmsToggle", "panelLabVisionControl",
    "tsl9IsaToggle", "tsl9IsaChimeSuppress",
    "tsl9InputMode", "nagMethod", "torqueRightScroll", "nagDiagTsl9", "vehicleSetup", "/api/profile/select",
]:
    assert removed not in dashboard, f"obsolete dashboard feature remains: {removed}"

assert "BUS OFF" in dashboard
print("dashboard feature promotion contract: PASS")
