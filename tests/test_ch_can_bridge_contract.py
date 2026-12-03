"""CH CAN BLE bridge integration contracts."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ChCanBridgeContractTest(unittest.TestCase):
    def test_runtime_uses_only_chassis_can_b_receive_path(self):
        runtime = (ROOT / "can_runtime.h").read_text()
        ino = next(ROOT.glob("*.ino")).read_text()
        ble = (ROOT / "s3xy_ble.h").read_text()
        self.assertEqual(runtime.count("chCanBridgeObserve("), 1)
        twai = runtime.split("static void canTaskTwai(void* arg) {", 1)[1]
        twai = twai.split("static void canTaskMcp", 1)[0]
        self.assertIn("chCanBridgeObserve(f.identifier", twai)
        self.assertIn('#include "ch_can_bridge.h"', ino)
        self.assertIn("chCanBridgeInit();", ino)
        self.assertIn("if (!BLEDevice::init(chCanBridgeName)) return false;", ble)
        self.assertIn("chCanBleDrainPackets();", ble)
        self.assertIn("S3XY_CMD_APPLY_BLE_NAME", ble)
        self.assertIn("chCanBridgeDiscardQueue();", ble)

    def test_wired_bridge_uses_can_task_owners(self):
        runtime = (ROOT / "can_runtime.h").read_text()
        ino = next(ROOT.glob("*.ino")).read_text()
        mcp, twai = runtime.split("static void canTaskTwai(void* arg) {", 1)
        mcp = mcp.split("static void canTaskMcp(void* arg) {", 1)[1]
        twai = twai.split("// RECOVERY-ONLY CAN SUBSYSTEM SUPERVISOR", 1)[0]
        self.assertIn("chCanBus1Enqueue(f, flags, countryRxEpoch);", twai)
        self.assertIn("chCanBridgeObserve(f.identifier, flags,", twai)
        self.assertNotIn("Can_A.", twai)
        self.assertNotIn("chCanBus1Drain(", twai)
        self.assertIn("chCanBus1Drain(", mcp)
        self.assertLess(mcp.index("tsl9InputServiceCanA();"), mcp.index("chCanBus1Drain("))
        self.assertLess(mcp.index("chCanBus1Breaker.record("), mcp.index("mcpReinit()"))
        self.assertLess(ino.index("chCanBus1Init();"), ino.index("xTaskCreatePinnedToCore(canTaskMcp"))

    def test_api_and_dashboard_cover_name_and_per_id_switches(self):
        web = (ROOT / "web_api.h").read_text()
        dash = (ROOT / "dashboard_source.html").read_text()
        for route in (
            "/api/chcan/status", "/api/chcan/bridge", "/api/chcan/name",
            "/api/chcan/filter/add", "/api/chcan/filter/update",
            "/api/chcan/filter/remove", "/api/chcan/planner-preset"):
            self.assertIn(f'server.on("{route}"', web)
            if route != "/api/chcan/status":
                self.assertIn(route, dash)
        for element in (
            "chCanName", "chCanNameApply", "chCanBridgeToggle", "chCanNewId",
            "chCanAddId", "chCanFilters", "chCanState", "chCanStats"):
            self.assertIn(f'id="{element}"', dash)
        self.assertIn("data-chcan-toggle", dash)
        self.assertIn("data-chcan-remove", dash)
        self.assertIn("s.observed||[]", dash)
        self.assertIn("chCanObservedSummary", dash)
        self.assertIn("f.description||'未知 / 未标注报文'", dash)
        self.assertIn("result == CH_CAN_BRIDGE_CONFIG_NOT_FOUND", web)
        self.assertIn("jw.beginArray(\"observed\")", web)
        self.assertIn("chCanBridgeDescription(entry.id)", web)
        self.assertIn("pollDue('chcan',1000,fetchChCan", dash)
        self.assertIn("6e400001-b5a3-f393-e0a9-e50e54dccaec", dash)
        self.assertIn("6e400003-b5a3-f393-e0a9-e50e54dccaec", dash)
        self.assertIn('prefs.begin("chcanble", false)', (ROOT / "ch_can_bridge.h").read_text())

    def test_diagnostic_records_cover_restore_tx_boot_and_backlog(self):
        import subprocess
        bridge = (ROOT / "ch_can_bridge.h").read_text()
        logic = (ROOT / "vehicle_logic.h").read_text()
        ino = next(ROOT.glob("*.ino")).read_text()
        ble = (ROOT / "s3xy_ble.h").read_text()
        self.assertEqual(logic.count("chCanBridgeObserveTx(out.identifier"), 4)
        self.assertIn("doInjectGtwTierRestore(f);", (ROOT / "can_runtime.h").read_text())
        self.assertIn("#define CH_CAN_BRIDGE_TLSSC_DIAGNOSTIC 1", ino)
        self.assertIn("s3xyBluetoothEnabled = true;", ino)
        self.assertIn("chCanBridgeObserveBoot((uint8_t)esp_reset_reason(), rtcBootCount);", ino)
        self.assertIn('prefs.getUChar("spProfile", 0) == 1u', bridge)
        self.assertIn('!contextInstalled && chCanBridgeApplyPlannerPreset()', bridge)
        self.assertIn('prefs.putUChar("spProfile", 1u)', bridge)
        self.assertIn("chCanBridgeObserveBusOff((uint8_t)alertSt.state", (ROOT / "can_runtime.h").read_text())
        self.assertIn("CH_CAN_BRIDGE_QUEUE_LENGTH = 256u", bridge)
        self.assertIn("xQueueReceive(chCanBridgeQueue, &oldest, 0)", bridge)
        drain = ble.split("static void chCanBleDrainPackets() {", 1)[1]
        drain = drain.split("static bool chCanBleApplyDeviceName()", 1)[0]
        self.assertLess(drain.index("if (!ready) return;"), drain.index("xQueueReceive"))
        self.assertNotIn("if (!ready) {", drain)

        html = (ROOT / "tools/ch_can_ble_capture.html").read_text()
        script = r"""
const fs = require('fs');
const assert = require('assert');
const RECORD_NAMES = ['RX', 'TX', 'BOOT', 'BUS_OFF'];
const html = fs.readFileSync(process.argv[1], 'utf8');
const start = html.indexOf('function decodePacket(bytes)');
const end = html.indexOf('\nfunction lineFor', start);
assert(start >= 0 && end > start);
eval(html.slice(start, end));
const rx = Uint8Array.from([0x31,3,0,0,8,0,0x80,1,2,3,4,5,6,7,0,0,0x78,0x56,0x34,0x12]);
const decodedRx = decodePacket(rx);
assert.equal(decodedRx.id, 0x331); assert.equal(decodedRx.record, 'RX');
assert.equal(decodedRx.deviceMs, 0x12345678); assert.equal(decodedRx.dataHex, '80 01 02 03 04 05 06 07');
const tx = rx.slice(); tx[14] = 1; tx[15] = 7;
assert.equal(decodePacket(tx).record, 'TX'); assert.equal(decodePacket(tx).status, 7);
const boot = rx.slice(); boot[14] = 2; boot.set([1,3,0x78,0x56,0x34,0x12], 6);
const decodedBoot = decodePacket(boot);
assert.equal(decodedBoot.resetReason, 3); assert.equal(decodedBoot.bootCount, 0x12345678);
const busOff = rx.slice(); busOff.set([0,0,0,0], 0); busOff[14] = 3;
busOff.set([2,2,0x80,0,3,0,0x34,0x12], 6);
const decodedBusOff = decodePacket(busOff);
assert.equal(decodedBusOff.record, 'BUS_OFF'); assert.equal(decodedBusOff.twaiState, 2);
assert.equal(decodedBusOff.txErrorCounter, 128); assert.equal(decodedBusOff.rxErrorCounter, 3);
assert.equal(decodedBusOff.busOffOrdinal, 0x1234);
assert.equal(decodePacket(rx.slice(0, 16)).deviceMs, null);
assert.throws(() => decodePacket(rx.slice(0, 19)));
console.log('BLE capture parser: PASS');
"""
        subprocess.run(["node", "--eval", script, str(ROOT / "tools/ch_can_ble_capture.html")], check=True)


if __name__ == "__main__":
    unittest.main()
