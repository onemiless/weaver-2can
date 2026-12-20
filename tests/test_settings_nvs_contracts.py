"""Settings NVS contracts.

Schema 2/3 migrations, R79 keys and the BLE-preserving reset were removed;
feature-domain and promoted-API checks live in test_feature_domain_contract.py
and test_promoted_feature_api_contract.py. What remains here is the firmware
settings reset boundary.
"""
import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
API = (ROOT / "web_api.h").read_text()
LOGIC = (ROOT / "vehicle_logic.h").read_text()


def block(text: str, start: str, end: str) -> str:
    begin = text.index(start)
    return text[begin:text.index(end, begin)]


class SettingsNvsContracts(unittest.TestCase):
    def test_settings_reset_clears_application_namespaces_only(self):
        helper = block(API, "static bool resetFirmwareSettingsPreserveProfile()", "static bool factoryResetAllNvs()")
        found = set(re.findall(r'"([A-Za-z0-9]+)"', helper))
        # Preserved features' namespaces are cleared; leftovers of removed
        # features are cleared too.
        for ns in ("nag", "countrylab", "features", "labv3fd", "preheat", "researchcap", "lanegraph"):
            self.assertIn(ns, found)
        # Profile, Wi-Fi and schema metadata survive a settings reset.
        for ns in ("v3profile", "wifiap", "t2meta", "canDiag"):
            self.assertNotIn(ns, found)
        self.assertNotIn("nvs_flash_erase", helper)

    def test_settings_reset_holds_tx_and_never_clears_busoff(self):
        handler = block(API, "static void httpResetFirmwareSettings()", "static void httpFactoryReset()")
        self.assertLess(handler.index("prepareCanForMaintenance()"), handler.index("setCanTxAdministrativeHold(true)"))
        self.assertLess(handler.index("setCanTxAdministrativeHold(true)"),
                        handler.index("resetFirmwareSettingsPreserveProfile()"))
        self.assertIn("restartT2CanSafely()", handler)
        self.assertIn('\\"profilePreserved\\":true', handler)
        self.assertNotIn("canBusOffPersistenceReset", handler)

    def test_removed_schema_migrations_stay_gone(self):
        for removed in ("NVS_SCHEMA_CURRENT = 3", "featureConfigMigrateToSchema3",
                        "featureConfigMigrateToSchema2", "r79CfgLoad", "r79CfgSave",
                        "resetNvsKeepBle"):
            self.assertNotIn(removed, LOGIC + API, removed)


if __name__ == "__main__":
    unittest.main()
