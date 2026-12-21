//! Retained type 0 configurations over a dword-only adapter.
use super::*;
use core::cell::{Cell, RefCell};
use proptest::prelude::*;

const MSI: u16 = 0x40;
const EXP: u16 = 0x80;
const STATUS: u32 = 0xaad0_0000;
struct Space {
    words: [Cell<u32>; 64],
    writes: RefCell<std::vec::Vec<(u16, u32)>>,
    reject: Cell<Option<u16>>,
    left: Cell<usize>,
    accesses: Cell<usize>,
}
impl Space {
    fn new(flags: u16) -> Self {
        let c = Self {
            words: core::array::from_fn(|_| Cell::new(0)),
            writes: RefCell::default(),
            reject: Cell::new(None),
            left: Cell::new(usize::MAX),
            accesses: Cell::new(0),
        };
        c.set(0, 0x2345_9876);
        c.set(PCI_COMMAND, STATUS | 0x406);
        c.set(BAR0, 0x1100_0004);
        c.set(BAR0 + 4, 3);
        c.set(ROM, 0x1110_0000);
        c.set(LINE, 0x010a);
        c.set(CACHE, 0x2211);
        c.set(0x34, u32::from(MSI));
        c.set(MSI, u32::from(flags) << 16 | 0x8005);
        c.set(MSI + 4, 0x4444_1000);
        if flags & MSI_64 != 0 {
            c.set(MSI + 8, 1);
        }
        c.set(MSI + msi_data(flags), 0xabcd_00f0);
        if flags & MSI_MASKABLE != 0 {
            c.set(MSI + msi_data(flags) + 4, u32::MAX - 1);
        }
        c.set(EXP, 0x0002_0010);
        c.set(EXP + PCI_EXP_DEVCTL, STATUS | 0x2244);
        c.set(EXP + PCI_EXP_LNKCTL, STATUS | 0x0152);
        c.set(EXP + PCI_EXP_DEVCTL2, STATUS | 0x0400);
        c.set(EXP + LINK2, STATUS | 3);
        c
    }
    fn set(&self, off: u16, v: u32) {
        self.words[usize::from(off / 4)].set(v);
    }
    fn get(&self, off: u16) -> u32 {
        self.words[usize::from(off / 4)].get()
    }
    fn alive(&self) -> bool {
        self.accesses.set(self.accesses.get() + 1);
        let n = self.left.get();
        self.left.set(n.saturating_sub(1));
        n > 0
    }
    fn reset(&self, flags: u16) {
        self.set(PCI_COMMAND, STATUS);
        self.set(BAR0, 4);
        self.set(BAR0 + 4, 0);
        self.set(ROM, 0);
        self.set(LINE, 0x100);
        self.set(CACHE, 0);
        self.set(MSI, (u32::from(flags & MSI_FIXED) << 16) | 0x8005);
        for off in (MSI + 4..MSI + 24).step_by(4) {
            self.set(off, 0);
        }
        for off in [PCI_EXP_DEVCTL, PCI_EXP_LNKCTL, PCI_EXP_DEVCTL2, LINK2] {
            self.set(EXP + off, STATUS);
        }
    }
}
impl PciConfig for Space {
    fn read32(&self, off: u16) -> u32 {
        if !self.alive() {
            return u32::MAX;
        }
        self.get(off)
    }
    fn write32(&self, off: u16, value: u32) {
        if !self.alive() || self.reject.get() == Some(off) {
            return;
        }
        self.writes.borrow_mut().push((off, value));
        if off == PCI_COMMAND
            || [PCI_EXP_DEVCTL, PCI_EXP_LNKCTL, PCI_EXP_DEVCTL2, LINK2]
                .contains(&off.saturating_sub(EXP))
        {
            let prior = self.get(off);
            self.set(off, (prior & 0xffff_0000 & !value) | (value & 0xffff));
        } else {
            self.set(off, value);
        }
    }
}
#[test]
fn power_cycle_preserves_control_and_status() {
    for flags in [0x25, 0xa5, 0x125, 0x1a5, 0x7a5] {
        let c = Space::new(flags);
        let s = SavedFunction::capture(&c).unwrap();
        assert_eq!(s.key().id.vendor, 0x9876);
        assert_eq!(s.command(), 0x406);
        assert_eq!(s.bar(0), Some(0x1100_0004));
        assert_eq!(s.bar(6), None);
        let m = s.msi().unwrap();
        assert_eq!(m.vectors, 4);
        assert_eq!(m.message.address >> 32, u64::from(flags & MSI_64 != 0));
        assert_eq!(
            m.message.data,
            if flags & MSI_EXT != 0 {
                0xabcd_00f0
            } else {
                0xf0
            }
        );
        assert_eq!(
            m.mask,
            if flags & MSI_MASKABLE != 0 {
                Some(u32::MAX - 1)
            } else {
                None
            }
        );
        s.quiesce(&c).unwrap();
        assert_eq!(c.get(PCI_COMMAND), STATUS | 0x400);
        assert_eq!(c.get(MSI) & 0x1_0000, 0);
        c.reset(flags);
        s.restore(&c).unwrap();
        assert_eq!(c.get(PCI_COMMAND), STATUS | 0x406);
        for off in [PCI_EXP_DEVCTL, PCI_EXP_LNKCTL, PCI_EXP_DEVCTL2, LINK2] {
            assert_eq!(c.get(EXP + off) & 0xffff_0000, STATUS);
        }
        assert_eq!(SavedFunction::capture(&c).unwrap(), s);
        let writes = c.writes.borrow();
        assert_eq!(writes.last(), Some(&(PCI_COMMAND, 0x406)));
        let hi = writes.iter().position(|&(off, _)| off == BAR0 + 4).unwrap();
        let lo = writes.iter().position(|&(off, _)| off == BAR0).unwrap();
        assert!(hi < lo);
    }
}
#[test]
fn header_only_and_no_one_shot_replay() {
    let c = Space::new(0);
    c.set(PCI_COMMAND, 6);
    let s = SavedFunction::capture(&c).unwrap();
    assert_eq!(s.msi(), None);
    c.set(PCI_COMMAND, 0);
    s.restore(&c).unwrap();
    assert_eq!(c.get(PCI_COMMAND), 6);
    c.set(PCI_COMMAND, STATUS | 6);
    c.set(EXP + PCI_EXP_DEVCTL, 0x8041);
    c.set(EXP + PCI_EXP_LNKCTL, 0x0022);
    c.set(EXP + LINK2, 0x0413);
    let s = SavedFunction::capture(&c).unwrap();
    s.restore(&c).unwrap();
    assert_eq!(c.get(EXP + PCI_EXP_DEVCTL), 0x41);
    assert_eq!(c.get(EXP + PCI_EXP_LNKCTL), 2);
    assert_eq!(c.get(EXP + LINK2), 3);
}
#[test]
fn refuse_changed_function_before_writing() {
    for (off, word) in [
        (0, 0x2345_9877),
        (0x2c, 0x1200_9876),
        (MSI, 0x0025_8005),
        (EXP, 0x0001_0010),
    ] {
        let c = Space::new(0xa5);
        let s = SavedFunction::capture(&c).unwrap();
        c.set(off, word);
        assert_eq!(s.restore(&c), Err(SaveError::Changed));
        assert_eq!(s.quiesce(&c), Err(SaveError::Changed));
        assert_eq!(c.writes.borrow().len(), 0);
    }
}
#[test]
fn invalid_capability_chains_and_enabled_msix() {
    for (off, word, error) in [
        (CACHE, 0x0001_0000, SaveError::Header),
        (MSI, 0x8000_0011, SaveError::Msix),
        (MSI, 0x00a5_4405, SaveError::Capability),
        (MSI, 0x00a5_4005, SaveError::Capability),
        (MSI, 0x00f1_8005, SaveError::Capability),
        (MSI, 0x00a5_fc05, SaveError::Capability),
    ] {
        let c = Space::new(0xa5);
        if off == MSI && word == 0x00a5_fc05 {
            c.set(0xfc, 0x0001_0010);
        }
        c.set(off, word);
        assert_eq!(SavedFunction::capture(&c), Err(error));
    }
}
#[test]
fn bar_or_msi_failure_does_not_enable_dma() {
    for off in [BAR0, BAR0 + 4, MSI + 4, EXP + PCI_EXP_DEVCTL] {
        let c = Space::new(0xa5);
        let s = SavedFunction::capture(&c).unwrap();
        c.reset(0xa5);
        c.reject.set(Some(off));
        assert!(matches!(s.restore(&c), Err(SaveError::Readback(_))));
        assert_eq!(c.get(PCI_COMMAND) & 7, 0);
        assert_eq!(c.get(MSI) & 0x1_0000, 0);
    }
}
#[test]
fn removal_at_every_capture_and_restore_access() {
    let trial = |n| {
        let c = Space::new(0x1a5);
        c.left.set(n);
        let result = SavedFunction::capture(&c).and_then(|s| {
            s.quiesce(&c)?;
            c.reset(0x1a5);
            s.restore(&c)
        });
        (result, c.accesses.get())
    };
    let (ok, total) = trial(usize::MAX);
    assert_eq!(ok, Ok(()));
    assert!(total > 100);
    for i in 0..total {
        assert_eq!(trial(i).0, Err(SaveError::Gone), "access {i}");
    }
}
proptest! {
    #[test]
    fn conventional_msi_roundtrip(wide in any::<bool>(),mask in any::<bool>(),data in any::<u16>(),addr in any::<u32>(),bar in any::<u32>()){
        let flags=0x25|if wide{MSI_64}else{0}|if mask{MSI_MASKABLE}else{0};
        let c=Space::new(flags);
        c.set(MSI+4,addr&!3);
        c.set(MSI+msi_data(flags),u32::from(data));
        c.set(BAR0,bar&!0xf);
        let s=SavedFunction::capture(&c).unwrap();
        c.reset(flags);
        s.restore(&c).unwrap();
        prop_assert_eq!(SavedFunction::capture(&c).unwrap(),s);
    }
}
