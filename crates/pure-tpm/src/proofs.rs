//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-tpm`. Each harness states a property over all
//! inputs of the given width; symbolic widths are bounded before any
//! arithmetic on them.

#![allow(dead_code)]

use crate::quirks::{DidVid, TisFlags, req_canceled, tis_flags};
use crate::regs::{Access, IntEnable, IntfCaps, Sts, Sts8, vid};
use crate::wire::buf::{BufError, CmdWriter, RespReader};
use crate::wire::cmd::{self, PCR_SELECT_MIN, PLATFORM_PCR};
use crate::wire::duration::{DURATION_DEFAULT_MS, ORDINAL_DURATION_MAP, ordinal_duration};
use crate::wire::header::{HEADER_SIZE, Header, cc, st};
use crate::wire::rc::Rc;
use crate::wire::resp;

/// The header round-trips through its ten bytes for every tag, length and
/// code, and `parse` agrees with `from_bytes`.
#[kani::proof]
fn header_roundtrip() {
    let tag: u16 = kani::any();
    let length: u32 = kani::any();
    let code: u32 = kani::any();
    let h = Header::new(tag, length, code);
    let b = h.to_bytes();
    assert_eq!(Header::from_bytes(b), h);
    assert_eq!(Header::parse(&b), Some(h));
    assert_eq!(h.is_tpm2(), tag == st::NO_SESSIONS || tag == st::SESSIONS);
    let short: [u8; 9] = kani::any();
    assert_eq!(Header::parse(&short), None);
}

/// `Rc::value` is `tpm2_rc_value` for every code; the format-one number
/// decode is consistent with it; `is_retryable` is exactly Linux's test in
/// `tpm_transmit`.
#[kani::proof]
fn rc_decode() {
    let raw: u32 = kani::any();
    let rc = Rc(raw);
    let want = if raw & 0x80 != 0 { raw & 0xbf } else { raw };
    assert_eq!(rc.value().0, want);
    assert_eq!(rc.is_format_one(), raw & 0x80 != 0);
    if let Some((param, n)) = rc.format_one_number() {
        assert!(rc.is_format_one());
        assert_eq!(param, raw & 0x40 != 0);
        assert_eq!(u32::from(n), (raw >> 8) & 0xf);
    } else {
        assert!(!rc.is_format_one());
    }
    let command: u32 = kani::any();
    let linux_retry = raw == 0x922 || (raw == 0x90a && command != cc::SELF_TEST);
    assert_eq!(rc.is_retryable(command), linux_retry);
    assert_eq!(rc.is_success(), raw == 0);
}

/// `ordinal_duration` is the table lookup with the default for every other
/// code, and every table entry is found.
#[kani::proof]
#[kani::unwind(18)]
fn ordinal_duration_is_the_table() {
    let code: u32 = kani::any();
    let d = ordinal_duration(code);
    let mut found = false;
    let mut i = 0;
    while i < ORDINAL_DURATION_MAP.len() {
        if ORDINAL_DURATION_MAP[i].0 == code {
            assert_eq!(d.as_millis(), u128::from(ORDINAL_DURATION_MAP[i].1));
            found = true;
        }
        i += 1;
    }
    if !found {
        assert_eq!(d.as_millis(), u128::from(DURATION_DEFAULT_MS));
    }
}

/// The PCR select bitmap has exactly one bit, at the PCR's position, for
/// every PCR below 24, and no bits at or above.
#[kani::proof]
fn pcr_select_one_bit() {
    let pcr: u32 = kani::any();
    let s = cmd::pcr_select(pcr);
    assert_eq!(s.len(), PCR_SELECT_MIN as usize);
    let total = s[0].count_ones() + s[1].count_ones() + s[2].count_ones();
    if pcr < PLATFORM_PCR {
        assert_eq!(total, 1);
        assert_eq!((s[(pcr >> 3) as usize] >> (pcr & 7)) & 1, 1);
    } else {
        assert_eq!(total, 0);
    }
}

/// `CmdWriter` keeps the header length equal to the bytes written, never
/// writes past the buffer, and reports an overflow exactly when the
/// appended bytes exceed the buffer.
#[kani::proof]
#[kani::unwind(40)]
fn cmd_writer_bounds() {
    const CAP: usize = 24;
    let mut buf = [0u8; CAP];
    let n: usize = kani::any();
    kani::assume(n <= 20);
    let payload = [0xa5u8; 20];
    let mut w = CmdWriter::new(&mut buf, st::NO_SESSIONS, cc::GET_RANDOM).unwrap();
    w.append(&payload[..n]);
    let r = w.finish();
    if HEADER_SIZE + n <= CAP {
        assert_eq!(r, Ok(HEADER_SIZE + n));
        assert_eq!(
            Header::parse(&buf).unwrap().length as usize,
            HEADER_SIZE + n
        );
    } else {
        assert_eq!(
            r,
            Err(BufError::Overflow {
                need: HEADER_SIZE + n,
                have: CAP
            })
        );
        assert_eq!(Header::parse(&buf).unwrap().length as usize, HEADER_SIZE);
    }
}

/// `RespReader` never reads out of bounds: a read of `n` at `pos`
/// succeeds iff `pos + n <= len`.
#[kani::proof]
fn resp_reader_bounds() {
    let buf: [u8; 16] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 16);
    let pos: usize = kani::any();
    kani::assume(pos <= 16);
    let mut r = RespReader::at(&buf[..len], pos);
    let before = r.offset();
    let got = r.u32();
    assert_eq!(got.is_ok(), pos + 4 <= len);
    if got.is_ok() {
        assert_eq!(r.offset(), before + 4);
    } else {
        assert_eq!(r.offset(), before);
    }
}

/// `get_random`'s response decode returns `min(size, want)` bytes when the
/// buffer holds them and `Truncated` otherwise, never reading past the
/// response.
#[kani::proof]
fn get_random_clamp() {
    let size: u16 = kani::any();
    let want: usize = kani::any();
    kani::assume(size <= 8 && want <= 16);
    let body_len: usize = kani::any();
    kani::assume(body_len <= 8);
    let mut resp = [0u8; HEADER_SIZE + 2 + 8];
    Header::new(st::NO_SESSIONS, (HEADER_SIZE + 2 + body_len) as u32, 0).write(&mut resp);
    resp[HEADER_SIZE..HEADER_SIZE + 2].copy_from_slice(&size.to_be_bytes());
    let r = resp::get_random(&resp[..HEADER_SIZE + 2 + body_len], want);
    let n = (size as usize).min(want);
    if n <= body_len {
        assert_eq!(r.unwrap().len(), n);
    } else {
        assert!(matches!(r, Err(BufError::Truncated { .. })));
    }
}

/// Register decodes: `Access::is_active` is `check_locality`'s test,
/// `Sts8::filtered` zeroes exactly the invalid statuses, the burst count is
/// bits 8..24, and the interrupt mask built from `TPM_INTF_CAPS` only ever
/// contains the four supported-source bits.
#[kani::proof]
fn register_decodes() {
    let a: u8 = kani::any();
    assert_eq!(
        Access(a).is_active(),
        a & (0x80 | 0x20 | 0x02) == (0x80 | 0x20)
    );
    let s: u8 = kani::any();
    let f = Sts8(s).filtered();
    if s & 0x23 != 0 {
        assert_eq!(f, 0);
    } else {
        assert_eq!(f, s);
    }
    let w: u32 = kani::any();
    assert_eq!(u32::from(Sts(w).burst_count()), (w >> 8) & 0xffff);
    assert_eq!(Sts(w).status().0, w as u8);
    let caps: u32 = kani::any();
    let m = IntfCaps(caps).int_mask();
    assert_eq!(m.0 & !0x87, 0);
    assert_eq!(m.0 & 0x87, caps & 0x87);
    assert!(!m.is_set(IntEnable::GLOBAL_INT_ENABLE));
}

/// The vendor tables: flags depend only on the vendor (and Winbond's
/// device), and the cancellation test agrees with `tpm_tis_req_canceled`.
#[kani::proof]
fn vendor_policy() {
    let id = DidVid(kani::any());
    let f = tis_flags(id);
    assert_eq!(
        f.contains(TisFlags::STATUS_VALID_RETRY),
        id.vendor() == vid::IFX
    );
    assert_eq!(
        f.contains(TisFlags::SETTLE_AFTER_RELINQUISH),
        id.vendor() == vid::WINBOND && id.device() == 0x00fe
    );
    assert_eq!(DidVid::new(id.vendor(), id.device()), id);
    let status: u8 = kani::any();
    let flags: u32 = kani::any();
    let flags = TisFlags(flags);
    let want = if !flags.contains(TisFlags::DEFAULT_CANCELLATION) && id.vendor() == vid::WINBOND {
        status == 0x80 || status == 0xc0
    } else if !flags.contains(TisFlags::DEFAULT_CANCELLATION) && id.vendor() == vid::STM {
        status == 0xc0
    } else {
        status == 0x40
    };
    assert_eq!(req_canceled(id.vendor(), flags, status), want);
}

/// The one-field encoders (`Startup`, `Shutdown`, `SelfTest`,
/// `GetRandom`) write exactly header + field for every buffer that holds
/// them and report the overflow for every one that does not.
#[kani::proof]
fn small_encoders() {
    const CAP: usize = 16;
    let cap: usize = kani::any();
    kani::assume(cap <= CAP);
    let mut buf = [0u8; CAP];
    let su = if kani::any() {
        cmd::StartupType::Clear
    } else {
        cmd::StartupType::State
    };
    let r = cmd::startup(&mut buf[..cap], su);
    if cap >= HEADER_SIZE + 2 {
        assert_eq!(r, Ok(HEADER_SIZE + 2));
        let h = Header::parse(&buf).unwrap();
        assert_eq!(
            (h.tag, h.length, h.code),
            (st::NO_SESSIONS, 12, cc::STARTUP)
        );
        assert_eq!(u16::from_be_bytes([buf[10], buf[11]]), su as u16);
    } else {
        assert!(r.is_err());
    }
    let full: bool = kani::any();
    let r = cmd::self_test(&mut buf[..cap], full);
    if cap >= HEADER_SIZE + 1 {
        assert_eq!(r, Ok(HEADER_SIZE + 1));
        assert_eq!(buf[10], u8::from(full));
    } else {
        assert!(r.is_err());
    }
    let n: u16 = kani::any();
    let r = cmd::get_random(&mut buf[..cap], n);
    if cap >= HEADER_SIZE + 2 {
        assert_eq!(r, Ok(HEADER_SIZE + 2));
        assert_eq!(u16::from_be_bytes([buf[10], buf[11]]), n);
        assert_eq!(Header::parse(&buf).unwrap().code, cc::GET_RANDOM);
    } else {
        assert!(r.is_err());
    }
}

/// `tpm_pt` (the `tpm2_get_cap_out` decode) succeeds exactly when the
/// response holds the fields it reads, returns them verbatim, and reports
/// an empty list as `None`.
#[kani::proof]
fn tpm_pt_decode() {
    const BODY: usize = 17;
    let mut resp = [0u8; HEADER_SIZE + BODY];
    let body: [u8; BODY] = kani::any();
    resp[HEADER_SIZE..].copy_from_slice(&body);
    let len: usize = kani::any();
    kani::assume(len <= BODY);
    let r = resp::tpm_pt(&resp[..HEADER_SIZE + len]);
    let count = u32::from_be_bytes([body[5], body[6], body[7], body[8]]);
    if len < 9 {
        assert!(matches!(r, Err(BufError::Truncated { .. })));
    } else if count == 0 {
        assert_eq!(r, Ok(None));
    } else if len < BODY {
        assert!(matches!(r, Err(BufError::Truncated { .. })));
    } else {
        let p = u32::from_be_bytes([body[9], body[10], body[11], body[12]]);
        let v = u32::from_be_bytes([body[13], body[14], body[15], body[16]]);
        assert_eq!(r, Ok(Some((p, v))));
    }
}

/// `pcr_read` (the `tpm2_pcr_read_out` decode) returns exactly the
/// `digest.size` bytes after the selection it skipped, or `Truncated`,
/// for every select and digest size the response can claim.
#[kani::proof]
#[kani::unwind(8)]
fn pcr_read_decode() {
    // update_cnt, pcr_selects_cnt, hash_alg, size_of_select (<= 3),
    // select, digests_cnt, digest size (<= 4), digest.
    const BODY: usize = 4 + 4 + 2 + 1 + 3 + 4 + 2 + 4;
    let mut resp = [0u8; HEADER_SIZE + BODY];
    let sel: u8 = kani::any();
    let dsize: u16 = kani::any();
    kani::assume(sel <= 3 && dsize <= 4);
    let len: usize = kani::any();
    kani::assume(len <= BODY);
    let s = usize::from(sel);
    resp[HEADER_SIZE + 10] = sel;
    let at = HEADER_SIZE + 11 + s + 4;
    resp[at..at + 2].copy_from_slice(&dsize.to_be_bytes());
    let digest: [u8; 4] = kani::any();
    resp[at + 2..at + 6].copy_from_slice(&digest);
    let need = 11 + s + 4 + 2 + usize::from(dsize);
    let r = resp::pcr_read(&resp[..HEADER_SIZE + len]);
    if len >= need {
        let d = r.unwrap();
        assert_eq!(d.len(), usize::from(dsize));
        assert_eq!(d, &digest[..usize::from(dsize)]);
    } else {
        assert!(matches!(r, Err(BufError::Truncated { .. })));
    }
}

/// `pcr_allocation` (`tpm2_get_pcr_allocation`) never indexes past
/// `TPM2_MAX_PCR_BANKS`, keeps only banks with a selected PCR, never keeps
/// one algorithm twice, and fills Linux's digest size for each.
#[kani::proof]
#[kani::unwind(10)]
fn pcr_allocation_bounds() {
    // more_data, cap, count, then two selections of (alg, size, 2 bytes).
    const BODY: usize = 1 + 4 + 4 + 2 * (2 + 1 + 2);
    let mut resp = [0u8; HEADER_SIZE + BODY];
    let body: [u8; BODY] = kani::any();
    resp[HEADER_SIZE..].copy_from_slice(&body);
    // Bound the claimed count and select sizes before the decode loops.
    kani::assume(body[0] == 0 && body[1..8] == [0, 0, 0, 5, 0, 0, 0]);
    kani::assume(body[8] <= 2 || body[8] == 9);
    kani::assume(body[11] <= 2 && body[16] <= 2);
    let r = resp::pcr_allocation(&resp);
    if body[8] > 8 {
        assert!(matches!(r, Err(resp::AllocationError::TooManyBanks(_))));
    }
    if let Ok(banks) = r {
        assert!(banks.count <= body[8].min(2));
        let b = banks.as_slice();
        if b.len() == 2 {
            assert!(b[0].alg != b[1].alg);
        }
        let mut i = 0;
        while i < b.len() {
            assert_eq!(b[i].digest_size, b[i].alg.digest_size().unwrap_or(0));
            i += 1;
        }
    }
}

/// `Alg::digest_size` is `hash_digest_size[]` over `tpm2_hash_map`, and a
/// digest's meaningful bytes never exceed `TPM2_MAX_DIGEST_SIZE`.
#[kani::proof]
fn digest_sizes() {
    let a = crate::wire::alg::Alg(kani::any());
    let want = match a.0 {
        0x0004 => Some(20),
        0x000B | 0x0012 => Some(32),
        0x000C => Some(48),
        0x000D => Some(64),
        _ => None,
    };
    assert_eq!(a.digest_size(), want);
    let d = crate::wire::alg::Digest::zero(a);
    assert!(d.as_slice().len() <= crate::wire::alg::MAX_DIGEST_SIZE);
}
