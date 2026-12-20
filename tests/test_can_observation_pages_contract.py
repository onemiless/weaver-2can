"""Read-only CAN observation entry points and turn-intent panel ownership."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
DASH = (ROOT / "dashboard_source.html").read_text()


class CanObservationPagesContractTest(unittest.TestCase):
    def test_observation_group_has_direct_entries(self):
        # CAN observation entries live on the LAB page; GPS and the old
        # wireless panel were retired, and CH CAN forwarding was removed.
        lab = DASH.split('<main class="page" data-page="lab">', 1)[1].split('</main>', 1)[0]
        self.assertIn("CAN 实时观察", lab)
        for panel in ("panelTurnObservation", "panelSummon", "panelRoad238"):
            self.assertIn(f'data-panel="{panel}"', lab)
        for retired in ("panelGps", "panelWireless", "panelContinuousAp", "panelBlink"):
            self.assertNotIn(f'id="{retired}"', DASH)
        self.assertNotIn('data-page="forward"', DASH)

    def test_turn_observation_is_read_only_and_polled(self):
        panel = DASH.split('<section class="panel" id="panelTurnObservation">', 1)[1]
        panel = panel.split('<section class="panel" id="panelSummon">', 1)[0]
        for element in ("turnIntent", "blindSpotLeft", "blindSpotRight", "turnAlc",
                        "turnVisualFresh", "turnStalk", "turn24a", "turnCk", "turnRaw"):
            self.assertIn(f'id="{element}"', panel)
        self.assertNotIn("<input", panel)
        self.assertEqual(panel.count("<button"), 1, "only the Back button")
        self.assertIn("p==='panelTurnObservation')pollDue('turn',800,fetchTurnObservation", DASH)
        fetch = DASH.split("async function fetchTurnObservation(){", 1)[1].split("\n", 1)[0]
        self.assertIn("jget('/api/turn/stats')", fetch)
        self.assertNotIn("post(", fetch)

    def test_html_ids_remain_unique(self):
        ids = [value for value in re.findall(r'\bid="([^"]+)"', DASH)
               if not value.startswith("${")]
        duplicates = sorted({value for value in ids if ids.count(value) > 1})
        self.assertEqual([], duplicates)


if __name__ == "__main__":
    unittest.main()
