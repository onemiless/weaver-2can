# Mode H reference fixtures

These five headers are byte-identical copies of completed T2CAN-Universal-v3.28.3-LP_YL. They are independent test oracles, never production includes.

`test_legacy_mode_h_suite.cpp` keeps the original v3.28.3 Rev1-Rev4 assertions against these frozen copies. Since the SL-style Rev.4 refinements (random-walk carrier, deadband fade, carrier slew, dynamic RAMP_OUT, Visual Rescue RAMP_IN), `test_mode_h_equivalence.cpp` compares the production engine with the root reference `nag_human_v4_pure.h` instead, including every named output/state/config member, and still checks the persisted config layout. Historical standalone Rev1/Rev2/Rev3 regression tests retain their original assertions against these fixtures. Current Rev4 regression tests include `mode_h_pure.h`.

`test_mode_h_module_contract.py` pins fixture SHA-256 hashes and rejects legacy production includes. Do not edit fixtures alongside the engine to make comparisons pass.
