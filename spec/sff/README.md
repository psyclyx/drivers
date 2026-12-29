# halos-sff (`sff`)

What an SFP or SFP+ module says about itself: the SFF-8472 serial ID page
(the 256-byte page SFF-8079 defined first) at I2C address `0xA0`, the
diagnostics page at `0xA2`, and the decisions every Linux NIC driver makes
from those bytes before classifying a module its own way. A `spec` crate
(one external specification family): pure functions over bytes, no
registers, no waiting, no `Hal`, no dependencies. `no_std`, no allocation,
`#![forbid(unsafe_code)]`. How the bytes are fetched is each driver's
(ixgbe bit-bangs `I2CCTL`; igb has the `I2CCMD` engine).

## Scope

| Item | What | Standard / Linux |
|------|------|------------------|
| `addr` | the `0xA0` and `0xA2` pages | SFF-8472 §4, §9; `IXGBE_I2C_EEPROM_DEV_ADDR{,2}`, `E1000_I2CCMD_SFP_{DATA,DIAG}_ADDR` |
| `byte` | identifier, 10G and Ethernet compliance, cable technology, nominal rate, single-mode length, vendor OUI, cable specification, diagnostic monitoring type, SFF-8472 compliance offsets | SFF-8472 Table 4-1; `IXGBE_SFF_*`, `E1000_SFF_*_OFFSET`, `IGB_SFF_8472_*` |
| `identifier`, `comp_10g`, `eth`, `cable`, `cable_spec`, `diag` | the field values with Linux's names (`eth` in `struct e1000_sfp_flags` bit order) | SFF-8024, SFF-8472 Tables 5-3, 8-5 |
| `Id` | the identification bytes, from a page image; vendor OUI packing; SFP / passive / active DA predicates | `ixgbe_identify_sfp_module_generic()` |
| `module_info`, `Module`, `DdmPolicy` | SFF-8079 (256 bytes) or SFF-8472 (512): ixgbe requires `DDM_IMPLEMENTED`, igb does not | `ixgbe_get_module_info()`, `igb_get_module_info()` |
| `locate` | an ethtool module-EEPROM offset as (page, byte) | `ixgbe_get_module_eeprom()`, `E1000_I2CCMD_SFP_DIAG_ADDR()` |

Users: ixgbe (`wire::sfp` classification, `Controller::module_info`), igb
(`sfp`: `I2CCMD` commands and `igb_set_sfp_media_type_82575()`). Moved out
of ixgbe's `wire::sfp` when igb became the second consumer; what stayed
there is ixgbe's (the `ixgbe_sfp_type` numbering, vendor qualification,
`ALLOW_ANY_SFP`).

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `module_info` | T3 | Kani `module_info_is_linux`: SFF-8472 exactly for a claimed revision, no address change, and diagnostics where required, for every byte pair under both policies; requiring diagnostics never adds the page; unit tests of both drivers' cases |
| `locate` | T3 | Kani `locate_round_trips` over every `u16`; proptest of the same |
| `Id` | T3 | Kani `vendor_oui_packs`; proptest: `from_page` takes each field from its Table 4-1 offset |
| constants | T1 | unit test: `eth` bits in `struct e1000_sfp_flags` order; values from the Linux headers |

Counts: 2 unit tests, 2 property tests, 1 doc test, 3 Kani harnesses
(`scripts/kani.sh -p sff`).

## Known gaps

* QSFP+ (SFF-8436) and the SFF-8472 diagnostics fields (alarm thresholds,
  calibrated readings) are not decoded: no driver here reads them.
* The `0xA2` address-change sequence (byte 92 bit 2) is reported, not
  performed, as in Linux.
