"""CH CAN GPS source coverage and actual-source dashboard labels."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class GpsChCanContractTest(unittest.TestCase):
    def test_only_verified_ch_gps_sources_are_decoded(self):
        runtime = (ROOT / "can_runtime.h").read_text()
        vehicle = (ROOT / "vehicle_logic.h").read_text()
        pure = (ROOT / "gps_pure.h").read_text()
        self.assertIn("case 0x04F:", runtime)
        self.assertIn("gpsObserve04f(f.data, f.data_length_code);", runtime)
        self.assertIn("case 0x2F8:", runtime)
        self.assertIn("gpsObserve2f8(f.data, f.data_length_code);", runtime)
        self.assertNotIn("case 0x3D2:", runtime)
        self.assertNotIn("case 0x3D9:", runtime)
        self.assertIn("gpsPosition04fDecode", pure)
        self.assertIn("gpsSpeed2f8Decode", pure)
        self.assertNotIn("gpsPosition3d2Decode", pure)
        self.assertIn("gpsPositionId = 0x04F", vehicle)
        self.assertIn("gpsSpeedId = 0x2F8", vehicle)

    def test_api_and_page_expose_actual_gps_source_and_accuracy(self):
        web = (ROOT / "web_api.h").read_text()
        dash = (ROOT / "dashboard_source.html").read_text()
        self.assertIn('jw.u32("positionId", gpsPositionId);', web)
        self.assertIn('jw.u32("speedId", gpsSpeedId);', web)
        self.assertIn('jw.boolean("accuracyValid", gpsPosition.accuracyValid);', web)
        self.assertIn('id="gpsPosTitle"', dash)
        self.assertIn('id="gpsSpeedTitle"', dash)
        self.assertIn("s.positionValid&&s.accuracyValid", dash)
        self.assertIn("0x04F 经纬度/精度", dash)
        self.assertIn("0x2F8 速度/航向", dash)

    def test_non_ch_gps_ids_are_not_mislabelled(self):
        pure = (ROOT / "ch_can_bridge_pure.h").read_text()
        self.assertIn('case 0x30A: return "DAS_object：辅助驾驶目标信息";', pure)
        self.assertIn('case 0x3D2: return "BMS_kwhCounter：电池充放电累计电量（非 CH GPS）";', pure)
        self.assertIn('case 0x3D9: return "UI_locationOffset：经纬度偏移（非绝对位置）";', pure)


if __name__ == "__main__":
    unittest.main()
