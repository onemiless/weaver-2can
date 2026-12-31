"""Driver Monitor contracts; original checks remain executable Python.

Each method has its own locals and helper definitions. See COVERAGE.md
for the former file mapping and retained assertion counts.
"""
import unittest
from contract_test_support import run_contract_cases


class DriverMonitorContracts(unittest.TestCase):

    def test_driver_monitor(self):
        """Retained from test_v36b9_driver_monitor_static.py."""
        from pathlib import Path

        root = Path(__file__).resolve().parents[1]
        ino_files = list(root.glob('*.ino'))
        ino = ino_files[0].read_text(encoding='utf-8')
        assert '#include "driver_monitor_capture_pure.h"' in ino
        assert '#include "driver_monitor_capture.h"' in ino

        pure = (root / 'driver_monitor_capture_pure.h').read_text(encoding='utf-8')
        cap = (root / 'driver_monitor_capture.h').read_text(encoding='utf-8')
        runtime = (root / 'can_runtime.h').read_text(encoding='utf-8')
        api = (root / 'web_api.h').read_text(encoding='utf-8')
        html = (root / 'dashboard_source.html').read_text(encoding='utf-8')

        # Universal fixed-window, read-only driver-monitor recorder.
        for token in ['DRIVER_MONITOR_PRE_MS = 2000', 'DRIVER_MONITOR_POST_MS = 5000',
                      'DRIVER_MONITOR_ID_STATUS2 = 0x389', 'DRIVER_MONITOR_ID_CARLOG = 0x5D9',
                      'DRIVER_MONITOR_ID_AUTOPILOT_DEBUG = 0x247']:
            assert token in cap, token
        assert 'activeProfileIsYl()' not in cap
        assert 'canTx' not in cap and 'twai_transmit' not in cap and 'Can_A.sendMessage' not in cap

        # Bus routing: both physical CAN A/B feed the universal observer.
        assert 'driverMonitorCaptureObserve(DRIVER_MONITOR_BUS_A' in runtime
        assert 'driverMonitorCaptureObserve(DRIVER_MONITOR_BUS_B' in runtime
        assert 'driverMonitorCaptureTick' in runtime

        # A-F fixed experiment labels.
        for label in ['FRONT · NORMAL', 'SCREEN GLANCE', 'SIDE LOOK', 'LOOK DOWN',
                      'TORQUE + LOOK AWAY', 'FRONT · NO TORQUE']:
            assert label in html, label
        for slot in 'ABCDEF':
            assert f'id="driverMonCap{slot}"' in html

        # LAB endpoints and CSV export.
        for route in ['/api/drivermonitor/stats', '/api/drivermonitor/start',
                      '/api/drivermonitor/reset', '/api/drivermonitor/log.csv']:
            assert route in api, route
        dm_api = api[api.index('// ─── Universal Driver Monitoring Capture'):api.index('static void httpSystemStats()')]
        assert 'activeProfileIsYl()' not in dm_api
        assert 'id="driverMonDownload"' in html and 'id="driverMonReset"' in html
        assert 'Driver Monitoring Capture · YL ONLY' not in html
        panel = html[html.index('id="panelLabDriverMonitor"'):]
        panel = panel[:panel.index('</section>')]
        assert '所有车辆' in panel and '只读' in panel  # ALL VEHICLES · READ ONLY

        # 0x389 interaction decoding is explicit and CSV carries raw + decoded state.
        for token in ['driverMonitorInteractionLevelPure', 'DRIVER_INTERACTING',
                      'DRIVER_NOT_INTERACTING', 'CONTINUED_DRIVER_NOT_INTERACTING']:
            assert token in pure + cap

        print('Driver Monitoring Capture universal regression contract OK')

    def test_driver_monitor_all_profiles(self):
        """Retained from test_v36b21_driver_monitor_all_profiles_static.py."""
        from pathlib import Path

        root = Path(__file__).resolve().parents[1]
        ino = next(root.glob('*.ino')).read_text(encoding='utf-8')
        cap = (root / 'driver_monitor_capture.h').read_text(encoding='utf-8')
        pure = (root / 'driver_monitor_capture_pure.h').read_text(encoding='utf-8')
        api = (root / 'web_api.h').read_text(encoding='utf-8')
        html = (root / 'dashboard_source.html').read_text(encoding='utf-8')

        assert 'driverMonitorCaptureInit();' in ino
        assert 'if (activeProfileIsYl()) driverMonitorCaptureInit();' not in ino

        # Driver Monitoring is universal/read-only: no profile gate in capture core or API block.
        assert 'activeProfileIsYl()' not in cap
        api_dm = api[api.index('// ─── Universal Driver Monitoring Capture'):api.index('static void httpSystemStats()')]
        assert 'activeProfileIsYl()' not in api_dm
        assert 'available only on Model Y L' not in api_dm

        # UI must not advertise YL-only support.
        assert 'Driver Monitoring Capture · YL ONLY' not in html
        assert 'YL ONLY · cabin/DMS CAN research' not in html
        assert 'Driver Monitoring Capture' in html
        panel = html[html.index('id="panelLabDriverMonitor"'):]
        panel = panel[:panel.index('</section>')]
        assert '所有车辆' in panel and '只读' in panel  # ALL VEHICLES · READ ONLY

        # CSV carries physical CAN side plus current profile bus-role name.
        assert 'physical_bus,bus_role' in api
        assert 'driverMonitorPhysicalBusName' in cap
        assert 'driverMonitorProfileBusName' in cap

        # Both physical buses must accept all research IDs.
        for token in ['BUS_A', 'BUS_B', '0x389', '0x5D9', '0x247', '0x399', '0x370']:
            assert token in pure

        print('v3.6d9a2 Driver Monitoring all-profile contract OK')

    def test_dms_standalone(self):
        """Retained from test_v372_dms_nag_lab_static.py (R79 composition removed)."""
        from pathlib import Path

        ROOT = Path(__file__).resolve().parents[1]
        ino = next(ROOT.glob("*.ino")).read_text()
        vl = (ROOT / "vehicle_logic.h").read_text()
        web = (ROOT / "web_api.h").read_text()
        dash = (ROOT / "dashboard_source.html").read_text()
        core = (ROOT / "can_core.h").read_text().replace('#include "mode_h_runtime.h"', (ROOT / "mode_h_runtime.h").read_text())

        assert '#include "driver_monitoring_pure.h"' in ino
        assert not (ROOT / "r79_dms_composition_pure.h").exists()
        assert not (ROOT / "r79_dms_nag_lab_pure.h").exists()
        assert 'bool     dmsControlEnabled;' not in core
        active = vl[vl.index('static bool dmsControlActive()'):vl.index('static inline bool dmsApplyFinal')]
        assert 'driverMonitoringControlSnapshot()' in active
        assert 'driverMonitoringDisablePolicyActivePure(' in active
        assert 'nagApGateSnapshot(apValid, apActive, apActiveSinceMs)' in active
        assert 'nagCfg.' not in active
        assert 'labMenuEnabled' not in active
        assert 'r79' not in active.lower()
        final = vl[vl.index('static inline bool dmsApplyFinal'):]
        final = final[:final.index('\n}\n')]
        assert 'driverMonitoringApplyOverlayPure(data, dmsControlActive())' in final
        assert 'dmsApplyFinal(out.data)' in vl
        assert 'getBool("dms43", migrated)' in vl
        assert 'featureBoolPersist("dmsDisable", enabled)' in vl
        assert 'p.putBool(key, enabled) > 0u' in vl
        assert 'hasArg("dmsControlEnabled")' not in web
        assert '/api/driver-monitoring/config' in web
        assert 'server.on("/api/lab/dms-nag' not in web
        assert 'id="nagDmsToggle"' not in dash
        assert 'id="driverMonitoringToggle"' in dash
        assert 'id="labDmsNagToggle"' not in dash
        assert 'Request cabin-camera monitoring off during Autopilot.' in dash
        # lab-lite exposes the stock/TX bit43 evidence.
        for key in ('jw.beginObject("dmsNag")', 'jw.u32("stockBit43", dmsStockBit43Local)',
                    'jw.boolean("txValid", dmsTxValid)', 'jw.boolean("active", dmsControlActive())'):
            assert key in web, key
        print('PASS standalone production DMS contract')

    def test_dms_nag_profiles(self):
        """Retained from test_v372_dms_nag_profiles_static.py."""
        from pathlib import Path

        ROOT = Path(__file__).resolve().parents[1]
        vp = (ROOT / "vehicle_profile.h").read_text(encoding="utf-8")
        vl = (ROOT / "vehicle_logic.h").read_text(encoding="utf-8")
        web = (ROOT / "web_api.h").read_text(encoding="utf-8")
        dash = (ROOT / "dashboard_source.html").read_text(encoding="utf-8")

        supported = vp[vp.index("static inline bool vehicleProfileDmsNagSupported"):]
        supported = supported[:supported.index("\n}\n")]
        assert "return vehicleProfileTopologyValid(id, topology);" in supported
        assert "activeProfileDmsNagSupported" in vp
        active = vl[vl.index('static bool dmsControlActive()'):vl.index('static inline bool dmsApplyFinal')]
        assert "activeProfileDmsNagSupported()" in active
        assert "driverMonitoringControlSnapshot()" in active
        assert "nagCfg." not in active
        assert "labMenuEnabled" not in active
        assert 'jw.boolean("supported", activeProfileDmsNagSupported());' in web
        assert "YL ONLY" not in dash
        assert "Request cabin-camera monitoring off during Autopilot." in dash
        print("PASS standalone DMS profile capability contract")

    def test_dms_ownership(self):
        """Retained from test_v390_r79_dms_ownership_contract.py (R79 owner removed)."""
        import pathlib
        import unittest


        ROOT = pathlib.Path(__file__).resolve().parents[1]


        def block(text: str, start: str, end: str) -> str:
            begin = text.rindex(start)
            finish = text.index(end, begin)
            return text[begin:finish]


        class DmsOwnershipContract(unittest.TestCase):
            @classmethod
            def setUpClass(cls):
                cls.ino = next(ROOT.glob("*.ino")).read_text()
                cls.core = (ROOT / "can_core.h").read_text().replace('#include "mode_h_runtime.h"', (ROOT / "mode_h_runtime.h").read_text())
                cls.logic = (ROOT / "vehicle_logic.h").read_text()
                cls.runtime = (ROOT / "can_runtime.h").read_text()
                cls.api = (ROOT / "web_api.h").read_text()

            def test_dms_is_standalone_production_policy(self):
                self.assertIn('#include "driver_monitoring_pure.h"', self.ino)
                self.assertNotIn("bool     dmsControlEnabled;", self.core)
                self.assertIn('getBool("dms43", migrated)', self.logic)
                self.assertIn('featureBoolPersist("dmsDisable", enabled)', self.logic)
                active = block(self.logic, "static bool dmsControlActive()", "static inline bool dmsApplyFinal")
                self.assertNotIn("labMenuEnabled", active)
                self.assertNotIn("nagCfg.", active)
                self.assertIn("driverMonitoringControlSnapshot()", active)
                self.assertIn("nagApGateSnapshot(apValid, apActive, apActiveSinceMs)", active)
                self.assertIn("apValid, apActive", active)

            def test_every_mux1_creation_path_gets_final_overlay(self):
                display = block(self.logic, "static esp_err_t mux1DisplayTransmit", "static void mux1CancelPendingLocked")
                self.assertIn("dmsApplyFinal(out.data)", display)
                self.assertIn("requireDms || dmsChanged", display)

            def test_stock_mux1_has_single_dms_owner(self):
                transmit = block(self.logic, "static bool dmsTransmit", "static void dmsObserveStock")
                self.assertIn("readMuxID(src.data) != 1u", transmit)
                self.assertIn("dmsControlActive()", transmit)
                self.assertIn("getBit(out.data, DMS_ENABLE_CABIN_CAMERA_BIT_PURE)", transmit)
                self.assertIn("mux1DisplayTransmit(&out, canTxEpochSnapshot(), CAN_TX_FRESH_VH, false,", transmit)
                self.assertIn("receivedMs, true);", transmit)
                fast = block(self.logic, "static bool mux1DrainFastPath", "static void dmsObserveStock")
                self.assertIn("mux1StockClaimed = dmsTransmit(f, stockRxMs);", fast)
                self.assertIn("mux1StockClaimed = mux1DrainFastPath(f, countryRxEpoch, stockRxMs, rxBudget);", self.runtime)
                self.assertIn("dmsObserveStock(f.data, f.data_length_code);", self.runtime)
                self.assertIn("visionControlObserveStock(f, countryRxEpoch, mux1StockClaimed, stockRxMs);", self.runtime)

            def test_api_is_independent_of_nag_config(self):
                self.assertIn('server.on("/api/driver-monitoring/config", HTTP_GET', self.api)
                self.assertIn('server.on("/api/driver-monitoring/config", HTTP_POST', self.api)
                self.assertNotIn('hasArg("dmsControlEnabled")', self.api)

        run_contract_cases(self, [DmsOwnershipContract], expected=4)


if __name__ == "__main__":
    unittest.main()
