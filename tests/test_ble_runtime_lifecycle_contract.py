"""BLE startup failure and web-task isolation regression contracts."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class BleRuntimeLifecycleContractTest(unittest.TestCase):
    def test_nimble_start_failures_are_not_reported_as_initialized(self):
        ble = (ROOT / "s3xy_ble.h").read_text()
        self.assertIn("if (!BLEDevice::init(chCanBridgeName)) return false;", ble)
        self.assertIn("if (!service->start()) return false;", ble)
        self.assertIn("return advertising->start();", ble)
        self.assertIn("chCanBleClearServerState();\n    BLEDevice::deinit(false);", ble)
        self.assertIn("chCanBleTx->setCallbacks(&chCanBleCharacteristicCallbacks);", ble)
        self.assertIn("return advertising->start();\n}\n\nstatic void chCanBleClearServerState", ble)

    def test_web_status_uses_snapshots_not_live_ble_objects_or_large_stack_arrays(self):
        web = (ROOT / "web_api.h").read_text()
        body = web.split("static String chCanBridgeStatusJson() {", 1)[1]
        body = body.split("static bool httpChCanBridgeResult", 1)[0]
        self.assertIn("static ChCanBridgeObservedEntry observed[CH_CAN_BRIDGE_MAX_OBSERVED];", body)
        self.assertIn('jw.boolean("clientConnected", chCanBleConnectedCount > 0);', body)
        self.assertIn('jw.boolean("subscribed", chCanBleNotifySubscribed);', body)
        self.assertNotIn("getConnectedCount()", body)
        self.assertNotIn("chCanBleNotificationsReady()", body)


if __name__ == "__main__":
    unittest.main()
