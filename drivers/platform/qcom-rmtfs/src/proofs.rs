//! Bounds of guarded windows and granted extents.
use crate::{Access, Sharing, Slot, Window, window::PAGE};
use qmi::rmtfs::{Direction, Entry};

#[kani::proof]
fn window_and_guards() {
    let base = u64::from(kani::any::<u32>());
    let len = kani::any::<u32>() as usize;
    let guard: bool = kani::any();
    if let Some(w) = Window::new(base, len, guard) {
        let r = w.region();
        let padding = if guard { PAGE as u64 } else { 0 };
        assert_eq!(r.base, base + padding);
        assert!(r.size > 0);
        assert_eq!(r.size + 2 * padding, len as u64);
        assert!(r.base + r.size <= 1u64 << 32);
    }
}

#[kani::proof]
fn location() {
    let base = 0x1_0000;
    let window = Window::new(base, 0x1_0000, true).unwrap();
    let e = Entry {
        sector: 0,
        address: kani::any(),
        count: kani::any(),
    };
    let limit: u32 = kani::any();
    if let Some(offset) = window.locate(e, limit) {
        assert_eq!(offset as u64 + base, u64::from(e.address));
        assert!(offset >= PAGE && e.count != 0);
        assert!(offset as u64 + u64::from(e.count) * 512 <= PAGE as u64 + u64::from(limit));
        assert!(limit <= 0xe000);
    }
}

#[kani::proof]
fn sector_address() {
    let window = Window::new(0x1_0000, 0x1_0000, false).unwrap();
    let volume = Slot::new(b"sample", 1u64 << 32, Access::ReadOnly);
    let e = Entry {
        sector: kani::any(),
        address: 0x1_0000,
        count: kani::any(),
    };
    if volume.check(window, 0x1_0000, e) {
        assert!(e.sector.checked_add(e.count - 1).is_some());
    }
    assert!(!volume.permits(Direction::Write));
}

#[kani::proof]
fn read_only() {
    let mut volume = Slot::new(b"sample", 10, Access::ReadOnly);
    volume.opened = kani::any();
    assert!(!volume.permits(Direction::Write));
    assert_eq!(volume.permits(Direction::Read), volume.opened);
}

#[kani::proof]
fn allowed_vmids() {
    let nav: bool = kani::any();
    let mode = if nav {
        Sharing::Navigation
    } else {
        Sharing::Modem
    };
    let g = mode.grants();
    assert_eq!(g[0].vmid, 3);
    assert_eq!(g[1].vmid, 15);
    assert_eq!(g[0].permissions | g[1].permissions, 6);
    if nav {
        assert_eq!(g[2].vmid, 43);
        assert_eq!(g[2].permissions, 6);
    } else {
        assert_eq!(g.len(), 2);
    }
}
