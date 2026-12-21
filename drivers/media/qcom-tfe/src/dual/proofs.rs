//! Shared-stride coverage, statistics capacity and retire checks.
use super::{Config, irq::synchronized, layout::compatible};
use crate::{Camif, Format, Layout, Pattern, Port, Stream, Sync};
use csi2::{Bayer, Raw};

#[kani::proof]
fn reciprocal_indices() {
    let mut local = crate::Config::new(2);
    local.camif = Some(Camif::new(Pattern::Bayer(Bayer::Rggb), 1, 0));
    let [a, b]: [u8; 2] = kani::any();
    let pair = Config::new([a, b], local, local);
    assert!(pair.is_ok() == (a < 3 && b < 3 && a != b));
    if let Ok(cfg) = pair {
        assert!(cfg.left.sync() == Sync::Master(b));
        assert!(cfg.right.sync() == Sync::Slave(a));
    }
}

#[kani::proof]
fn consumed_addresses_are_in_step() {
    let [left, right]: [u32; 2] = kani::any();
    let [a, b]: [usize; 2] = kani::any();
    let aligned = synchronized(left, right, [a, b]);
    assert!(aligned == synchronized(right, left, [b, a]));
    if aligned {
        let common = left as usize - a;
        assert!(common + b == right as usize);
    }
}

#[kani::proof]
fn pixel_stripes_are_adjacent() {
    let [a, b, x, y]: [u16; 4] = kani::any();
    let pitch: u32 = kani::any();
    let fmt = Format::Mipi(Raw::Bits10);
    let mut left = Stream::new(Port::Full, fmt, a, 1, pitch);
    left.stripe = x;
    let mut right = Stream::new(Port::Full, fmt, b, 1, pitch);
    right.stripe = y;
    if compatible(left, right)
        && let (Ok(l), Ok(r)) = (left.geometry(), right.geometry())
    {
        assert!(l.start == 0 && r.start == u32::from(a));
        assert!(l.row == r.start / 4 * 5);
        assert!(l.row + r.row == fmt.row(a + b).unwrap());
        assert!(l.row + r.row <= pitch);
        assert!(l.bytes == r.bytes);
    }
}

#[kani::proof]
fn secondary_statistics_stay_inside_mapping() {
    let first: u32 = kani::any();
    let second: u32 = kani::any();
    let mut layout = Layout::default();
    if layout.append(first).is_ok() {
        let offset = layout.slot_bytes;
        assert!(offset >= first as usize && offset % 64 == 0);
        if layout.append(second).is_ok() && layout.finish(8).is_ok() {
            assert!(offset + second as usize <= layout.slot_bytes);
            assert!(layout.bytes / 8 == layout.slot_bytes);
            assert!(layout.bytes - 1 <= u32::MAX as usize);
        }
    }
}
