//! Fill intervals, alignment, mode selection and fatal fault precedence.
use crate::{
    Action, Caps, Errata, Page, Status, Unsupported, Window,
    regs::{ABORT, ADDRESS, ENABLE, FILL_MODE, IGNORE, NVM, STAGE1, STAGE2, TRIGGER},
    wire::MIN_TRACE,
};

#[kani::proof]
fn checked_interval() {
    let align: u8 = kani::any();
    kani::assume(align < 12);
    let size: usize = kani::any();
    let va: u64 = kani::any();
    let cfg = Caps {
        midr: 0,
        alignment: 1usize << align,
        flag: false,
        errata: Errata::NONE,
    };
    let w = Window {
        offset: kani::any(),
        bytes: kani::any(),
    };
    if let Ok(l) = w.layout(cfg, va, size, Page::K4) {
        assert!(l.base >= va && l.base <= l.write);
        assert_eq!(l.write, va + w.offset as u64 + l.padding as u64);
        assert_eq!(l.write & ((1 << align) - 1), 0);
        assert!(l.capacity >= MIN_TRACE);
        assert_eq!(l.limit, l.write + l.capacity as u64);
        assert!(l.limit <= va + size as u64);
        assert!(l.padding + l.capacity <= w.bytes);
        assert!(l.offset + l.reserved <= size);
        let ctrl = l.control(kani::any());
        assert_eq!(ctrl & ADDRESS, l.limit);
        assert_eq!(ctrl & (NVM | ENABLE | FILL_MODE), 0);
        assert_eq!(ctrl & IGNORE, IGNORE);
    }
}
#[kani::proof]
fn guard_belongs_to_window() {
    let size: usize = kani::any();
    let cfg = Caps {
        midr: 0,
        alignment: 16,
        flag: false,
        errata: Errata::OVERWRITE | Errata::OVERRUN,
    };
    let w = Window {
        offset: kani::any(),
        bytes: kani::any(),
    };
    if let Ok(l) = w.layout(cfg, 0, size, Page::K4) {
        assert!(l.base >= w.offset as u64);
        assert_eq!(l.base & 4095, 0);
        assert_eq!(l.write, l.base + 256);
        assert!(l.limit + 4096 <= (w.offset + w.bytes) as u64);
        assert_eq!(l.reserved, l.padding + l.capacity + 4096);
    }
}
#[kani::proof]
fn fault_action() {
    let status = Status(kani::any());
    let event = status.action(kani::any(), kani::any(), Errata::NONE);
    if status.0 & (TRIGGER | ABORT) != 0 || matches!(status.ec(), STAGE1 | STAGE2) {
        assert_eq!(event, Action::Fatal);
    }
    if event == Action::Full {
        assert!(status.pending() && status.ec() == 0 && status.class() == 1);
    }
}
#[kani::proof]
fn support() {
    let cpu: u32 = kani::any();
    let id: u64 = kani::any();
    let dfr: u64 = kani::any();
    let result = Caps::decode(cpu, dfr, id, Errata::NONE);
    if let Ok(c) = result {
        assert!(c.alignment.is_power_of_two() && c.alignment <= 2048);
        assert!(!c.errata.contains(Errata::BROKEN));
        assert_eq!((dfr >> 40) & 15, 1);
    }
    if id & 16 != 0 && dfr >> 40 & 15 == 1 && matches!(dfr >> 44 & 15, 1..=14) {
        assert_eq!(result, Err(Unsupported::Owned.into()));
    }
}
