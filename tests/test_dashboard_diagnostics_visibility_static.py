from pathlib import Path


root = Path(__file__).resolve().parents[1]
dashboard = (root / "dashboard_source.html").read_text()

# Bluetooth was removed: no BLE diagnostics card or renderer remains.
assert 'id="diagBleLabel"' not in dashboard and 'id="diagBleCard"' not in dashboard
assert "function renderBluetooth(" not in dashboard

assert "PREVIOUS BOOT" in dashboard
assert "busOffEventUptimeMs" in dashboard
assert "busOffRecordBoot" in dashboard
assert "if(!r.ok)" in dashboard and "bus-off-persistence-clear-failed" in dashboard
assert "BUS OFF evidence" in dashboard
print("dashboard diagnostics visibility/persistence contract: PASS")
