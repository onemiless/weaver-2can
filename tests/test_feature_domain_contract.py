"""Feature domain contract after ULC/ALC/TLSSC/GPS removal.

Removed domains must stay gone (no NVS writers, routes or TX paths); the
read-only road-context and blind-spot observations remain.
"""
from pathlib import Path


root = Path(__file__).resolve().parents[1]
logic = (root / "vehicle_logic.h").read_text()
api = (root / "web_api.h").read_text()
ino = next(root.glob("*.ino")).read_text()
runtime = (root / "can_runtime.h").read_text()
product = logic + api + ino + runtime

for removed in [
    'begin("ulc"',
    'begin("alc293lab"',
    'server.on("/api/ulc/',
    'server.on("/api/lab/auto-lane-change/',
    'server.on("/api/auto-lane-change/',
    'server.on("/api/tlssc/',
    'server.on("/api/gps/',
    "/api/lab3f8/",
    "/api/lab/ulc-monitor/",
    "uiAutoLaneChangeObserveAndInjectCanB",
    "injectTLSSC",
    "NVS_SCHEMA_ULC",
    "featureConfigMigrateToSchema2",
    "featureConfigMigrateToSchema3",
    "lab3f8AccFollowRaw",
    "lab3f8UlcSpeedMode",
    "ulcNoConfirmTargetBus",
    "ulcNoConfirmInjectCanA",
    "tlsscGreen",
]:
    assert removed not in product, f"removed feature remains: {removed}"

for obsolete in ["ulcBus", "accfd", "ulcspd"]:
    assert f'getUChar("{obsolete}"' not in product
    assert f'putUChar("{obsolete}"' not in product

# Preserved read-only observations.
assert "roadContextRaw" in logic and "roadContextCountryCode" in logic
assert 'jw.u32("blindSpotLeft", blindLeft)' in api
assert 'jw.u32("blindSpotRight", blindRight)' in api

print("removed ULC/ALC/TLSSC/GPS domains stay absent; road/blind-spot observations kept: PASS")
