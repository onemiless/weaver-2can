"""S3XY feature and BLE Master must have independent controls and state."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class S3xyBleDecouplingContractTest(unittest.TestCase):
    def test_backend_has_independent_feature_and_hardware_state(self):
        ble = (ROOT / "s3xy_ble.h").read_text()
        web = (ROOT / "web_api.h").read_text()
        feature_handler = web.split("static void httpFeatureS3xy() {", 1)[1]
        feature_handler = feature_handler.split("static bool resetFirmwareSettingsPreserveProfileAndBle", 1)[0]
        self.assertIn('legacy.getBool("feature", true)', ble)
        self.assertIn('p.putBool("feature", enabled)', ble)
        self.assertIn('p.putBool("bt", enabled)', ble)
        self.assertIn("s3xyFeaturePersist(enabled)", feature_handler)
        self.assertNotIn("httpS3xyBluetoothEnable", feature_handler)
        self.assertNotIn("httpS3xyBluetoothDisable", feature_handler)
        self.assertIn('jw.boolean("s3xy", s3xyFeatureIsEnabled());', web)
        self.assertIn("action == S3XY_ACTION_NONE || !s3xyFeatureIsEnabled()", ble)
        init = ble.split("static bool s3xyMapperInit() {", 1)[1]
        init = init.split("static void s3xyClearTarget()", 1)[0]
        self.assertIn("BLESecurity::setForceAuthentication(false);", init)
        self.assertNotIn("BLESecurity::setForceAuthentication(true);", init)
        self.assertGreaterEqual(ble.count("BLESecurity::setForceAuthentication(false);"), 4)

    def test_dashboard_uses_ble_endpoints_for_master_and_feature_endpoint_only_for_s3xy(self):
        dash = (ROOT / "dashboard_source.html").read_text()
        master = dash.split("async function applyS3xyMaster(v){", 1)[1]
        master = master.split("window.__applyS3xyMaster=applyS3xyMaster;", 1)[0]
        self.assertIn("v?'/api/s3xy/bluetooth-enable':'/api/s3xy/bluetooth-disable'", master)
        self.assertNotIn("/api/features/s3xy", master)
        feature = dash.split("q('s3xyFeatureToggle').onchange=", 1)[1]
        feature = feature.split("q('bannedCarToggle')", 1)[0]
        self.assertIn("/api/features/s3xy?enabled=", feature)
        self.assertNotIn("applyS3xyMaster", feature)
        self.assertNotIn("q('s3MasterToggle')).checked=s3xyEnabled", dash)


if __name__ == "__main__":
    unittest.main()
