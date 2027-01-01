//! The log of what the firmware measured, in the "crypto agile" format of
//! the TCG PC Client Platform Firmware Profile (Linux
//! `include/linux/tpm_eventlog.h`: `__calc_tpm2_event_size`,
//! `drivers/char/tpm/eventlog/tpm2.c`).
//!
//! Little-endian, unlike everything that goes to the TPM. The log is only
//! a claim: who wants to rely on it compares [`replay`] with the PCRs.

use crate::wire::alg::{Alg, Digest, MAX_DIGEST_SIZE};

/// Event types (`enum tcpa_event_types`, `EV_EFI_*`).
pub mod ev {
    /// `EV_NO_ACTION`: says something and extends nothing.
    pub const NO_ACTION: u32 = 0x3;
    /// `EV_SEPARATOR`.
    pub const SEPARATOR: u32 = 0x4;
    /// `EV_IPL`: what a boot loader measures.
    pub const IPL: u32 = 0xd;
    /// `EV_EFI_VARIABLE_DRIVER_CONFIG`: `SecureBoot`, `PK`, `KEK`, `db`, `dbx`.
    pub const EFI_VARIABLE_DRIVER_CONFIG: u32 = 0x8000_0001;
    /// `EV_EFI_VARIABLE_BOOT`.
    pub const EFI_VARIABLE_BOOT: u32 = 0x8000_0002;
    /// `EV_EFI_BOOT_SERVICES_APPLICATION`: a program that was started.
    pub const EFI_BOOT_SERVICES_APPLICATION: u32 = 0x8000_0003;
    /// `EV_EFI_ACTION`.
    pub const EFI_ACTION: u32 = 0x8000_0007;
    /// `EV_EFI_VARIABLE_AUTHORITY`: the certificate that let a program start.
    pub const EFI_VARIABLE_AUTHORITY: u32 = 0x8000_00e0;
}

/// `TPM2_MAX_PCR_BANKS` algorithms at most in one log.
const MAX_ALGS: usize = crate::wire::MAX_PCR_BANKS;
const SIGNATURE: &[u8; 16] = b"Spec ID Event03\0";
const LOCALITY: &[u8; 16] = b"StartupLocality\0";

/// Little-endian fields, `None` past the end.
#[derive(Debug, Clone, Copy)]
struct Fields<'a>(&'a [u8]);
impl<'a> Fields<'a> {
    fn bytes(&mut self, n: usize) -> Option<&'a [u8]> {
        let (a, b) = self.0.split_at_checked(n)?;
        self.0 = b;
        Some(a)
    }
    fn u16(&mut self) -> Option<u16> {
        self.bytes(2)?.try_into().ok().map(u16::from_le_bytes)
    }
    fn u32(&mut self) -> Option<u32> {
        self.bytes(4)?.try_into().ok().map(u32::from_le_bytes)
    }
    fn size(&mut self) -> Option<usize> {
        usize::try_from(self.u32()?).ok()
    }
}

/// A log, after its first event was read: that one says how long the
/// digests in all others are.
#[derive(Debug, Clone, Copy)]
pub struct EventLog<'a> {
    algs: [(Alg, u16); MAX_ALGS],
    count: usize,
    events: &'a [u8],
}

/// One measurement (`struct tcg_pcr_event2_head`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event<'a> {
    /// Which PCR was extended.
    pub pcr: u32,
    /// One of [`ev`], or another.
    pub kind: u32,
    /// What was measured, or what describes it.
    pub data: &'a [u8],
    digests: [Option<(Alg, &'a [u8])>; MAX_ALGS],
}

impl<'a> Event<'a> {
    /// What the PCR of this bank was extended with.
    #[must_use]
    pub fn digest(&self, bank: Alg) -> Option<&'a [u8]> {
        let mut all = self.digests.iter().flatten();
        all.find(|(alg, _)| *alg == bank).map(|(_, d)| *d)
    }
    /// `UEFI_VARIABLE_DATA`: the name of the variable, in UCS-2, and its value.
    #[must_use]
    pub fn variable(&self) -> Option<(&'a [u8], &'a [u8])> {
        let mut f = Fields(self.data);
        f.bytes(16)?;
        let mut long = || {
            let b = f.bytes(8)?.try_into().ok()?;
            usize::try_from(u64::from_le_bytes(b)).ok()
        };
        let (name, value) = (long()?, long()?);
        Some((f.bytes(name.checked_mul(2)?)?, f.bytes(value)?))
    }
}

impl<'a> EventLog<'a> {
    /// `None` if `bytes` does not begin with a "Spec ID" event.
    #[must_use]
    pub fn parse(bytes: &'a [u8]) -> Option<Self> {
        let mut f = Fields(bytes);
        // struct tcg_pcr_event: the PCR, the type, a SHA-1 of zeros.
        f.bytes(4 + 4 + 20)?;
        let size = f.size()?;
        let mut head = Fields(f.bytes(size)?);
        if head.bytes(16)? != SIGNATURE {
            return None;
        }
        // platformClass, the version and the size of UINTN.
        head.bytes(8)?;
        let count = head.size().filter(|n| (1..=MAX_ALGS).contains(n))?;
        let mut algs = [(Alg::NULL, 0); MAX_ALGS];
        for a in &mut algs[..count] {
            *a = (Alg(head.u16()?), head.u16()?);
            if usize::from(a.1) > MAX_DIGEST_SIZE {
                return None;
            }
        }
        Some(Self {
            algs,
            count,
            events: f.0,
        })
    }
    /// The banks of the log.
    pub fn banks(&self) -> impl Iterator<Item = Alg> + '_ {
        self.algs[..self.count].iter().map(|a| a.0)
    }
    /// One event from `f`. `None` at the end, or if it is cut off.
    fn event(&self, f: &mut Fields<'a>) -> Option<Event<'a>> {
        let (pcr, kind) = (f.u32()?, f.u32()?);
        let count = f.size().filter(|n| *n <= self.count)?;
        let mut digests = [None; MAX_ALGS];
        for d in &mut digests[..count] {
            let alg = Alg(f.u16()?);
            let known = self.algs[..self.count].iter().find(|a| a.0 == alg)?;
            *d = Some((alg, f.bytes(usize::from(known.1))?));
        }
        let size = f.size()?;
        Some(Event {
            pcr,
            kind,
            data: f.bytes(size)?,
            digests,
        })
    }
    /// All events after the first, up to the end or the first that is not
    /// whole.
    pub fn events(&self) -> impl Iterator<Item = Event<'a>> + use<'a> {
        let (log, mut f) = (*self, Fields(self.events));
        // Memory behind the last event is zero: no digest, which no real
        // event has.
        core::iter::from_fn(move || log.event(&mut f).filter(|e| e.digests[0].is_some()))
    }
}

/// What a PCR has to be if the log is true. `hash` is the bank's
/// algorithm over both slices, one after the other.
///
/// linux: none; TCG PC Client Platform Firmware Profile §10.4.5.3 for the
/// locality that PCR 0 begins with.
pub fn replay(
    log: &EventLog<'_>,
    bank: Alg,
    pcr: u32,
    mut hash: impl FnMut(&[u8], &[u8], &mut [u8]),
) -> Option<Digest> {
    let size = usize::from(bank.digest_size()?);
    log.banks().find(|b| *b == bank)?;
    let mut now = Digest::zero(bank);
    for e in log.events().filter(|e| e.pcr == pcr) {
        if e.kind == ev::NO_ACTION {
            if let Some([locality]) = e.data.strip_prefix(LOCALITY).filter(|_| pcr == 0) {
                now.bytes[size - 1] = *locality;
            }
            continue;
        }
        let before = now;
        hash(
            &before.bytes[..size],
            e.digest(bank)?,
            &mut now.bytes[..size],
        );
    }
    Some(now)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn head() -> Vec<u8> {
        let mut spec = SIGNATURE.to_vec();
        spec.extend([0, 0, 0, 0, 0, 2, 0, 2]);
        spec.extend(2u32.to_le_bytes());
        for (alg, size) in [(4u16, 20u16), (11, 32)] {
            spec.extend(alg.to_le_bytes());
            spec.extend(size.to_le_bytes());
        }
        spec.push(0);
        let mut v = Vec::new();
        v.extend([0; 4]);
        v.extend(ev::NO_ACTION.to_le_bytes());
        v.extend([0; 20]);
        v.extend((spec.len() as u32).to_le_bytes());
        v.extend(spec);
        v
    }
    fn event(pcr: u32, kind: u32, fill: u8, data: &[u8]) -> Vec<u8> {
        let mut v = Vec::new();
        v.extend(pcr.to_le_bytes());
        v.extend(kind.to_le_bytes());
        v.extend(2u32.to_le_bytes());
        v.extend([4, 0]);
        v.extend([fill; 20]);
        v.extend([11, 0]);
        v.extend([fill; 32]);
        v.extend((data.len() as u32).to_le_bytes());
        v.extend(data);
        v
    }
    /// Not a hash, but everything that goes in shows in what comes out.
    fn mix(a: &[u8], b: &[u8], out: &mut [u8]) {
        for (i, o) in out.iter_mut().enumerate() {
            *o = a[i].wrapping_mul(3).wrapping_add(b[i]);
        }
    }

    #[test]
    fn reads_and_replays() {
        let mut v = head();
        v.extend(event(0, ev::NO_ACTION, 0, b"StartupLocality\0\x03"));
        v.extend(event(0, 8, 5, b"x"));
        v.extend(event(7, ev::SEPARATOR, 9, &[0; 4]));
        v.extend([0; 64]);
        let log = EventLog::parse(&v).unwrap();
        assert_eq!(log.events().count(), 3);
        assert_eq!(log.banks().collect::<Vec<_>>(), [Alg::SHA1, Alg::SHA256]);
        let d = log.events().nth(1).unwrap();
        assert_eq!(d.digest(Alg::SHA256), Some(&[5u8; 32][..]));
        assert_eq!(d.digest(Alg::SHA384), None);
        let zero = replay(&log, Alg::SHA256, 0, mix).unwrap();
        // The locality is the last byte of what it starts with.
        assert_eq!((zero.bytes[0], zero.bytes[31]), (5, 3 * 3 + 5));
        let seven = replay(&log, Alg::SHA256, 7, mix).unwrap();
        assert_eq!(seven.as_slice(), [9; 32]);
        assert_eq!(replay(&log, Alg::SHA384, 7, mix), None);
    }

    #[test]
    fn variables() {
        let mut data = std::vec![7u8; 16];
        data.extend(2u64.to_le_bytes());
        data.extend(1u64.to_le_bytes());
        data.extend(b"d\0b\0\x01");
        let mut v = head();
        v.extend(event(7, ev::EFI_VARIABLE_DRIVER_CONFIG, 1, &data));
        let log = EventLog::parse(&v).unwrap();
        let e = log.events().next().unwrap();
        assert_eq!(e.variable(), Some((&b"d\0b\0"[..], &[1u8][..])));
    }

    proptest! {
        // Firmware writes this, so whatever is in it, reading it ends.
        #[test]
        fn anything_ends(noise in prop::collection::vec(any::<u8>(), 0..400), cut in 0usize..600) {
            let mut v = head();
            v.extend(event(1, 1, 1, b"abc"));
            v.extend(&noise);
            v.truncate(cut);
            if let Some(log) = EventLog::parse(&v) {
                for e in log.events() {
                    let _ = e.variable();
                }
                let _ = replay(&log, Alg::SHA256, 1, mix);
            }
            let _ = EventLog::parse(&noise);
        }
    }
}
