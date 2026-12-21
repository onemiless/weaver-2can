from pathlib import Path


root = Path(__file__).resolve().parents[1]
api = (root / "web_api.h").read_text()
logic = (root / "vehicle_logic.h").read_text()


def function_body(source: str, signature: str) -> str:
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 0
    for pos in range(brace, len(source)):
        if source[pos] == "{":
            depth += 1
        elif source[pos] == "}":
            depth -= 1
            if depth == 0:
                return source[brace : pos + 1]
    raise AssertionError(f"unclosed function: {signature}")


assert 'server.on("/api/nag/h-profile/stats"' in api
assert 'server.on("/api/nag/h-profile/update"' in api
assert 'server.on("/api/nag/h-profile/reset"' in api
assert "/api/nag-human-lab/" not in api
for handler in [
    "httpNagHumanProfileStats",
    "httpNagHumanProfileUpdate",
]:
    body = function_body(api, f"static void {handler}()")
    assert "httpRequireLab()" not in body
assert "labMenuEnabled && enabled && apActive" not in logic

# Pedal Response (0x334) was removed.
assert "/api/pedalmap/" not in api
assert 'server.on("/api/ap-right-scroll' not in api
# TSL9 (method, hands-on downgrade, scroll input) and manual profile setup were removed.
assert "tsl9" not in api.lower()
assert 'hasArg("method")' not in api
assert 'server.on("/api/profile/select"' not in api
# Nag routes are always registered; Mode H TX is gated by detected bus roles.
assert "activeProfileNagSupported" not in api
assert '"modeHBusReady"' in api and '"modeHBusMismatchReason"' in api
assert '"canADetectedRole"' in api and '"canBDetectedRole"' in api
assert 'server.on("/api/isa-suppression/config", HTTP_GET' in api
assert 'server.on("/api/isa-suppression/config", HTTP_POST' in api
assert 'server.on("/api/driver-monitoring/config", HTTP_GET' in api
assert 'server.on("/api/driver-monitoring/config", HTTP_POST' in api
assert 'hasArg("dmsControlEnabled")' not in api

print("promoted Mode H, standalone DMS/ISA, bus auto-detect API contract: PASS")
