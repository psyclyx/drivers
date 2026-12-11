//! Planning an STE or CD update the SMMU can never see half-done (Linux
//! `arm_smmu_write_entry()`, `arm_smmu_entry_qword_diff()`).
//!
//! The hardware reads an entry with 64-bit single-copy atomicity only, so
//! an update of several qwords must be sequenced. The plan is up to three
//! images; the caller writes each (only the qwords that differ from what
//! is in memory) and then invalidates the SMMU's cached copy (`CFGI_STE` or
//! `CFGI_CD` and a `CMD_SYNC`) before the next:
//!
//! * **no used bit changes** (only bits the hardware ignores, or "safe"
//!   bits): one step, the target;
//! * **hitless** (exactly one qword's used bits change): first every bit
//!   the current entry ignores takes its new value, then the one critical
//!   qword is stored, then the bits the target ignores are cleaned up;
//! * **disruptive** (several qwords' used bits change): `V` is cleared,
//!   qwords 1..7 are written, then qword 0 with `V` set.

use super::ENTRY_QWORDS;

/// An entry image (eight qwords).
pub type Image = [u64; ENTRY_QWORDS];

/// The images to store, in order, each followed by an invalidation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    steps: [Image; 3],
    len: u8,
}

impl Plan {
    /// The images, in order. Empty when the entry already holds the target.
    #[must_use]
    pub fn steps(&self) -> &[Image] {
        &self.steps[..self.len as usize]
    }

    /// Was the update hitless (the entry stayed valid throughout)?
    #[must_use]
    pub fn is_disruptive(&self) -> bool {
        self.len == 3 && self.steps[0][0] == 0
    }

    fn push(&mut self, cur: &mut Image, next: Image) {
        if *cur != next {
            self.steps[self.len as usize] = next;
            self.len += 1;
            *cur = next;
        }
    }
}

/// `arm_smmu_write_entry()`'s plan for turning `entry` into `target`,
/// given each one's used bits (`get_used`) and the bits that may change in
/// any order while both use them (`get_update_safe`).
#[must_use]
pub fn plan(
    entry: &Image,
    target: &Image,
    cur_used: &Image,
    target_used: &Image,
    safe: &Image,
) -> Plan {
    let mut unused_update = [0u64; ENTRY_QWORDS];
    let mut diff = 0u8;
    for i in 0..ENTRY_QWORDS {
        // "Safe is only used for bits that are used by both entries"
        let safe_i = safe[i] & target_used[i] & cur_used[i];
        // "Bits can change because they are not currently being used"
        let cur_used_i = cur_used[i] & !safe_i;
        unused_update[i] = (entry[i] & cur_used_i) | (target[i] & !cur_used_i);
        if unused_update[i] & target_used[i] != target[i] {
            diff |= 1 << i;
        }
    }

    let mut p = Plan {
        steps: [[0; ENTRY_QWORDS]; 3],
        len: 0,
    };
    let mut cur = *entry;
    if diff.is_power_of_two() {
        // Hitless: the critical qword changes in one 64-bit store.
        let crit = diff.trailing_zeros() as usize;
        unused_update[crit] = entry[crit];
        p.push(&mut cur, unused_update);
        let mut s = cur;
        s[crit] = target[crit];
        p.push(&mut cur, s);
        p.push(&mut cur, *target);
    } else if diff != 0 {
        // Disruptive: V = 0, fill, then qword 0 with V = 1.
        let mut s = cur;
        s[0] = 0;
        p.push(&mut cur, s);
        let mut s = *target;
        s[0] = 0;
        p.push(&mut cur, s);
        p.push(&mut cur, *target);
    } else {
        p.push(&mut cur, *target);
    }
    p
}

/// Which qwords of `next` differ from `cur` (the stores a step makes).
#[must_use]
pub fn changed(cur: &Image, next: &Image) -> u8 {
    let mut m = 0u8;
    for i in 0..ENTRY_QWORDS {
        if cur[i] != next[i] {
            m |= 1 << i;
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::super::cd::{Cd, MAIR, Tcr};
    use super::super::ste::{CdTablePtr, S1Dss, S2Cfg, StreamOpts};
    use super::*;
    use crate::wire::Ste;
    use proptest::prelude::*;
    use std::format;
    use std::string::String;

    fn ste_plan(a: &Ste, b: &Ste) -> Plan {
        plan(&a.0, &b.0, &a.used(), &b.used(), &Ste::update_safe(a, b))
    }

    /// What the hardware does with an STE image, ignoring the bits that
    /// may change in any order: its used bits and their values, or
    /// nothing for an invalid entry.
    fn hw_view(x: &Image, used: fn(&Image) -> Image, safe: &Image) -> Image {
        let u = used(x);
        let mut v = [0u64; ENTRY_QWORDS];
        for i in 0..ENTRY_QWORDS {
            v[i] = x[i] & u[i] & !safe[i];
        }
        v
    }

    /// Every mixture of two consecutive images (the hardware may fetch
    /// between any two qword stores) must look to the hardware like the
    /// old configuration, the new one, or an invalid entry, and the last
    /// image must be the target.
    fn check(
        cur: &Image,
        target: &Image,
        used: fn(&Image) -> Image,
        safe: &Image,
        p: &Plan,
    ) -> Result<(), String> {
        let views = [hw_view(cur, used, safe), hw_view(target, used, safe)];
        let mut prev = *cur;
        for (k, step) in p.steps().iter().enumerate() {
            let ch = changed(&prev, step);
            for sub in 0u16..256 {
                let sub = sub as u8;
                if sub & !ch != 0 {
                    continue;
                }
                let mut m = prev;
                for i in 0..ENTRY_QWORDS {
                    if sub & (1 << i) != 0 {
                        m[i] = step[i];
                    }
                }
                let v = hw_view(&m, used, safe);
                let invalid = m[0] & 1 == 0 && used(&m)[0] == 1;
                let cd_invalid = m[0] & (1 << 31) == 0 && used(&m)[0] == 1 << 31;
                if !(views.contains(&v) || invalid || cd_invalid) {
                    return Err(format!("step {k}, mixture {sub:#b}: hardware sees {m:x?}"));
                }
            }
            prev = *step;
        }
        if prev != *target {
            return Err(format!("ends at {prev:x?}, not {target:x?}"));
        }
        Ok(())
    }

    fn ste_used(x: &Image) -> Image {
        Ste(*x).used()
    }
    fn cd_used(x: &Image) -> Image {
        Cd(*x).used()
    }

    fn stes() -> impl Strategy<Value = Ste> {
        let o = (any::<bool>(), any::<bool>()).prop_map(|(a, b)| StreamOpts {
            attr_types_ovr: a,
            s1stalld: b,
            ..StreamOpts::default()
        });
        (0u8..5, o, any::<u32>(), 0u8..3, any::<bool>(), any::<u16>()).prop_map(
            |(k, o, addr, dss, ats, vmid)| {
                let dss = [S1Dss::Terminate, S1Dss::Bypass, S1Dss::Ssid0][dss as usize];
                match k {
                    0 => Ste::INVALID,
                    1 => Ste::abort(),
                    2 => Ste::bypass(&o),
                    3 => Ste::cdtable(
                        CdTablePtr {
                            addr: u64::from(addr) << 6,
                            s1fmt: 0,
                            s1cdmax: (addr % 4) as u8,
                        },
                        dss,
                        ats,
                        &o,
                    ),
                    _ => Ste::s2(
                        S2Cfg {
                            vmid,
                            vtcr: u64::from(addr),
                            vttbr: u64::from(addr) << 12,
                            fwb: false,
                            stall: false,
                        },
                        ats,
                        &o,
                    ),
                }
            },
        )
    }

    #[test]
    fn linux_kunit_transitions() {
        let o = StreamOpts::default();
        let s1 = Ste::cdtable(
            CdTablePtr {
                addr: 0x1000,
                s1fmt: 0,
                s1cdmax: 0,
            },
            S1Dss::Ssid0,
            false,
            &o,
        );
        // abort -> bypass changes only qword 0: hitless, one store.
        let p = ste_plan(&Ste::abort(), &Ste::bypass(&o));
        assert_eq!(p.steps().len(), 1);
        assert!(!p.is_disruptive());
        // bypass -> S1 changes qwords 0 and 1: hitless via the unused-bit
        // pre-fill (qword 1 is unused by bypass without ATTR_TYPES_OVR).
        let p = ste_plan(&Ste::bypass(&o), &s1);
        assert!(!p.is_disruptive());
        assert_eq!(p.steps().last(), Some(&s1.0));
        // S1 -> S2 changes several used qwords: disruptive.
        let s2 = Ste::s2(
            S2Cfg {
                vmid: 3,
                vtcr: 0x1234,
                vttbr: 0x8000,
                fwb: false,
                stall: false,
            },
            false,
            &o,
        );
        let p = ste_plan(&s1, &s2);
        assert!(p.is_disruptive());
        assert_eq!(p.steps().len(), 3);
        // No change: no steps.
        assert_eq!(ste_plan(&s1, &s1).steps().len(), 0);
    }

    proptest! {
        #[test]
        fn ste_updates_are_never_torn(a in stes(), b in stes()) {
            let safe = Ste::update_safe(&a, &b);
            let p = ste_plan(&a, &b);
            if let Err(e) = check(&a.0, &b.0, ste_used, &safe, &p) {
                prop_assert!(false, "{:x?} -> {:x?}: {}", a, b, e);
            }
        }

        #[test]
        fn cd_updates_are_never_torn(asid in any::<u16>(), ttb in any::<u32>(), asid2 in any::<u16>(), which in 0u8..3) {
            let tcr = Tcr::s1_4k(48, 48, true).unwrap();
            let a = Cd::s1(asid, tcr, u64::from(ttb) << 12, MAIR, false);
            let b = match which {
                0 => Cd::INVALID,
                1 => Cd::s1(asid2, tcr, u64::from(ttb) << 12, MAIR, false),
                _ => Cd::s1(asid, tcr, (u64::from(ttb) + 1) << 12, MAIR, false),
            };
            for (x, y) in [(a, b), (b, a)] {
                let p = plan(&x.0, &y.0, &x.used(), &y.used(), &[0; 8]);
                if let Err(e) = check(&x.0, &y.0, cd_used, &[0; 8], &p) {
                    prop_assert!(false, "{:x?} -> {:x?}: {}", x, y, e);
                }
            }
        }
    }
}
