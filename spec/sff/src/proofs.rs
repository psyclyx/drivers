//! Kani harnesses for the pure functions (`scripts/kani.sh -p sff`).

use crate::{DdmPolicy, Id, Module, SFF_8472_UNSUPPORTED, addr, diag, locate, module_info};

/// SFF-8472 is reported only for a module claiming a revision, with no
/// address change, and with diagnostics where the policy requires them;
/// the dump length follows. Every byte pair, both policies.
#[kani::proof]
fn module_info_is_linux() {
    let rev: u8 = kani::any();
    let mon: u8 = kani::any();
    let req: bool = kani::any();
    let p = if req {
        DdmPolicy::Required
    } else {
        DdmPolicy::Ignored
    };
    let m = module_info(rev, mon, p);
    let want = rev != SFF_8472_UNSUPPORTED
        && mon & diag::ADDRESS_CHANGE == 0
        && (!req || mon & diag::DDM_IMPLEMENTED != 0);
    assert_eq!(m == Module::Sff8472, want);
    assert!(m.eeprom_len() == 256 || m.eeprom_len() == 512);
    // Requiring diagnostics never adds the second page.
    if module_info(rev, mon, DdmPolicy::Required) == Module::Sff8472 {
        assert_eq!(module_info(rev, mon, DdmPolicy::Ignored), Module::Sff8472);
    }
}

/// Every dump offset below 512 has exactly one (page, byte), and maps
/// back; nothing above does.
#[kani::proof]
fn locate_round_trips() {
    let o: u16 = kani::any();
    match locate(o) {
        Some((a, b)) => {
            assert!(a == addr::A0 || a == addr::A2);
            let back = u16::from(b) + if a == addr::A2 { 256 } else { 0 };
            assert_eq!(back, o);
        }
        None => assert!(o >= 512),
    }
}

/// The OUI packing puts the three bytes in 31:8 and leaves 7:0 clear.
#[kani::proof]
fn vendor_oui_packs() {
    let id = Id {
        oui: kani::any(),
        ..Id::default()
    };
    let v = id.vendor_oui();
    assert_eq!(v & 0xFF, 0);
    assert_eq!(v.to_be_bytes()[..3], id.oui);
}
