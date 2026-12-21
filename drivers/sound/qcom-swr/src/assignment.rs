//! Enumeration and unicast lifetimes. Number allocation is independent
//! of the manager interrupt handle's lifetime. A detached number can be
//! reused while other device ports and the handle remain live.
use crate::{Error, Invalid, Result};
use soundwire::{Number, wire::DEVICES};

pub(crate) struct Assignments {
    enumeration: u64,
    latest: u64,
    number: [u64; DEVICES as usize],
    online: u16,
}

impl Assignments {
    pub(crate) const fn new() -> Self {
        Self {
            enumeration: 0,
            latest: 0,
            number: [0; DEVICES as usize],
            online: 0,
        }
    }
    pub(crate) const fn enumeration(&self) -> u64 {
        self.enumeration
    }
    pub(crate) fn successor(&self) -> Result<u64> {
        self.latest
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Generation))
    }
    pub(crate) fn reset(&mut self, stamp: u64) {
        self.enumeration = stamp;
        self.latest = stamp;
        self.number.fill(stamp);
        self.online = 0;
    }
    pub(crate) const fn get(&self, n: Number) -> u64 {
        self.number[(n.get() - 1) as usize]
    }
    pub(crate) const fn online(&self, n: Number) -> bool {
        self.online & (1 << n.get()) != 0
    }
    pub(crate) fn observe(&mut self, n: Number) -> Result<()> {
        if self.get(n) == 0 {
            return Err(Error::Invalid(Invalid::Generation));
        }
        self.online |= 1 << n.get();
        Ok(())
    }
    pub(crate) fn retire(&mut self, mask: u16) -> Result<()> {
        let retire = mask & self.online;
        if retire == 0 {
            return Ok(());
        }
        let stamp = self.successor();
        // Zero is invalid on a running link. If all identities have been
        // consumed, invalidate every affected number before failing closed.
        let value = stamp.unwrap_or(0);
        for (i, slot) in self.number.iter_mut().enumerate() {
            if retire & (2 << i) != 0 {
                *slot = value;
            }
        }
        self.online &= !retire;
        self.latest = stamp?;
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    #[kani::unwind(14)]
    fn retire_only_the_selected_numbers() {
        let a = Number::new(kani::any());
        let b = Number::new(kani::any());
        let (Some(a), Some(b)) = (a, b) else { return };
        let old: u64 = kani::any();
        kani::assume(old != 0);
        let mut bus = Assignments::new();
        bus.reset(old);
        bus.observe(a).unwrap();
        bus.observe(b).unwrap();
        let out = bus.retire(1 << a.get());
        assert_eq!(out.is_err(), old == u64::MAX);
        assert_eq!(bus.enumeration(), old);
        assert_ne!(bus.get(a), old);
        assert!(!bus.online(a));
        if a != b {
            assert_eq!(bus.get(b), old);
            assert!(bus.online(b));
        }
        if out.is_err() {
            assert!(bus.observe(a).is_err());
        }
    }
}
