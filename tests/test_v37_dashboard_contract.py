from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
DASHBOARD = (ROOT / "dashboard_source.html").read_text()


class DashboardV37Contract(unittest.TestCase):
    def test_required_production_controls_and_fixed_status_copy(self):
        for token in ("STOCK", "TSL9 Input Assist", "ISA Suppression"):
            self.assertIn(token, DASHBOARD)

    def test_retired_r79_controls_are_absent(self):
        for token in (
            "R79 Transport", "POST-MUX2 TX", "PRE-MUX1 TX",
            "Periodic Scheduler", "Quiet Window Event Anchor",
            "ROAMING Mirror Ratio", "ROAMING MUX1 Burst", "MUX0 → TX Delay",
            "R79 bit18", "Fixed R79 Policy", 'id="panelLabR79"',
        ):
            self.assertNotIn(token, DASHBOARD)

    def test_removed_blinker_and_r79_routes_are_absent(self):
        for token in (
            "/api/r79/", "/api/blinkA/", 'id="blinkNoaStabilization"',
            'id="blinkCancelPause"', "renderHomeBlinkerState(",
        ):
            self.assertNotIn(token, DASHBOARD)

    def test_production_routes_are_wired(self):
        self.assertIn("tsl9InputMode", DASHBOARD)


if __name__ == "__main__":
    unittest.main()
