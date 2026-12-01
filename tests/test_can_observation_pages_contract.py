"""Read-only CAN observation entry points and turn-intent panel ownership."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
DASH = (ROOT / "dashboard_source.html").read_text()


class CanObservationPagesContractTest(unittest.TestCase):
    def test_observation_group_has_direct_entries(self):
        # CAN observation entries live on the LAB page; GPS and the old
        # wireless panel were retired (forwarding has its own page).
        lab = DASH.split('<main class="page" data-page="lab">', 1)[1].split('</main>', 1)[0]
        self.assertIn("CAN 实时观察", lab)
        for panel in ("panelTurnObservation", "panelContinuousAp", "panelSummon",
                      "panelRoad238"):
            self.assertIn(f'data-panel="{panel}"', lab)
        for retired in ("panelGps", "panelWireless"):
            self.assertNotIn(f'id="{retired}"', DASH)
        self.assertIn('<main class="page" data-page="forward">', DASH)

    def test_turn_observation_is_read_only_and_polled(self):
        panel = DASH.split('<section class="panel" id="panelTurnObservation">', 1)[1]
        panel = panel.split('<section class="panel" id="panelSummon">', 1)[0]
        for element in ("blinkIntent", "blindSpotLeft", "blindSpotRight", "blinkBehavior",
                        "blinkAlc", "blinkVisualFresh", "blinkTurn", "blink24a",
                        "blinkCk", "blinkRaw"):
            self.assertIn(f'id="{element}"', panel)
        self.assertNotIn("blinkToggle2", panel)
        self.assertNotIn("blinkApply", panel)
        blink_controls = DASH.split('<section class="panel" id="panelBlink">', 1)[1]
        blink_controls = blink_controls.split('<section class="panel" id="panelTurnObservation">', 1)[0]
        self.assertNotIn('id="blinkIntent"', blink_controls)
        self.assertIn("p==='panelBlink'||p==='panelTurnObservation'", DASH)
        self.assertIn("pollDue('blink',800,fetchBlink", DASH)

    def test_html_ids_remain_unique(self):
        ids = [value for value in re.findall(r'\bid="([^"]+)"', DASH)
               if not value.startswith("${")]
        duplicates = sorted({value for value in ids if ids.count(value) > 1})
        self.assertEqual([], duplicates)


if __name__ == "__main__":
    unittest.main()
