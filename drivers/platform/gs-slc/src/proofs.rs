//! Packed partition fields.
use crate::{
    Granule,
    wire::{Config, split},
};
#[kani::proof]
fn checked_resize() {
    let v: u32 = kani::any();
    if let Ok((id, units)) = split(v) {
        assert!(id < 64);
        assert!(Granule::Kib8.bytes(units) < 1 << 35);
        assert_eq!((u32::from(id) << 22) | units, v);
    }
}
#[kani::proof]
fn enable_arguments() {
    let cfg = Config {
        virtual_id: kani::any(),
        priority: kani::any(),
        pbha: kani::any(),
        sizes: kani::any(),
    };
    if let Ok(cmd) = cfg.allocate() {
        assert_eq!(
            cmd[1].to_le_bytes(),
            [cfg.priority, cfg.virtual_id, cfg.pbha as u8, 0]
        );
        assert_eq!(cmd[3], 1);
    }
}
