//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-ufs`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use hw::BusAddr;

use crate::eh::{ErrorState, Escalation, UicErrors, uic_err};
use crate::irq::{CONTROL_PATH_BITS, Irq};
use crate::queue::{Outcome, Tag, Tags, outcome};
use crate::quirks::Quirks;
use crate::regs::{self, Cap};
use crate::ucd::{index_of, ucd_size};
use crate::wire::desc::{DeviceDesc, GeometryDesc, UnitDesc};
use crate::wire::uic::{PaLayerAttr, attr_id, mib_sel, pwr_mode};
use crate::wire::upiu::{Header, Query, TaskRequest, query_request};
use crate::wire::utrd::{
    CqEntry, DataDirection, PRDT_DATA_BYTE_COUNT_MAX, PrdtError, RequestHeader, UcdLayout, Utrd,
    ocs, prdt_entry, read_prdt_entry,
};

fn any_header() -> Header {
    let iid: u8 = kani::any();
    let cst: u8 = kani::any();
    kani::assume(iid < 16 && cst < 16);
    Header {
        transaction_code: kani::any(),
        flags: kani::any(),
        lun: kani::any(),
        task_tag: kani::any(),
        iid,
        command_set_type: cst,
        function: kani::any(),
        response: kani::any(),
        status: kani::any(),
        ehs_length: kani::any(),
        device_information: kani::any(),
        data_segment_length: kani::any(),
    }
}

fn any_request_header() -> RequestHeader {
    let dd: u8 = kani::any();
    let ct: u8 = kani::any();
    kani::assume(dd < 3 && ct < 16);
    RequestHeader {
        cci: kani::any(),
        ehs_length: kani::any(),
        enable_crypto: kani::any(),
        interrupt: kani::any(),
        data_direction: DataDirection::from_bits(dd),
        command_type: ct,
        dunl: kani::any(),
        ocs: kani::any(),
        cds: kani::any(),
        ldbc: kani::any(),
        dunu: kani::any(),
    }
}

/// The UPIU header codec is a bijection on its fields (4-bit IID and
/// command set type).
#[kani::proof]
fn upiu_header_roundtrip() {
    let h = any_header();
    assert_eq!(Header::decode(&h.encode()), h);
}

/// The UTRD/UTMRD request header codec round-trips, and the DW0 bits sit
/// where UFSHCI puts them (CT 31:28, DD 26:25, I 24).
#[kani::proof]
fn request_header_roundtrip() {
    let h = any_request_header();
    let b = h.encode();
    assert_eq!(RequestHeader::decode(&b), h);
    let dw0 = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    assert_eq!(dw0 >> 28, u32::from(h.command_type));
    assert_eq!((dw0 >> 25) & 3, h.data_direction as u32);
    assert_eq!((dw0 >> 24) & 1, u32::from(h.interrupt));
}

/// A UTRD round-trips for every UCD address and PRDT length, in dword and
/// byte granularity, and the offsets are Linux's.
#[kani::proof]
fn utrd_roundtrip() {
    let h = any_request_header();
    let ucd: u64 = kani::any();
    let n: u16 = kani::any();
    let gran: bool = kani::any();
    let u = Utrd::new(h, BusAddr(ucd), UcdLayout::LINUX, n, gran);
    assert_eq!(Utrd::decode(&u.encode()), u);
    if gran {
        assert_eq!(u.response_upiu_offset, 512);
        assert_eq!(u.prd_table_offset, 1024);
        assert_eq!(u.prd_table_length, n.wrapping_mul(16));
    } else {
        assert_eq!(u.response_upiu_offset, 128);
        assert_eq!(u.prd_table_offset, 256);
        assert_eq!(u.prd_table_length, n);
    }
}

/// `prdt_entry` accepts exactly the spec's segments (1..=256 KiB, dword
/// multiple, dword aligned, below 4 GiB without 64-bit addressing) and
/// encodes `DBC = len - 1`.
#[kani::proof]
fn prdt_entry_spec() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let s64: bool = kani::any();
    let r = prdt_entry(BusAddr(addr), len, s64);
    let len_ok = len != 0 && len <= PRDT_DATA_BYTE_COUNT_MAX && len % 4 == 0;
    match r {
        Ok(e) => {
            assert!(len_ok && addr % 4 == 0);
            assert!(addr.checked_add(u64::from(len) - 1).is_some());
            assert!(s64 || addr + u64::from(len) <= 1 << 32);
            assert_eq!(read_prdt_entry(&e[..], 0), (BusAddr(addr), len));
        }
        Err(PrdtError::Length(l)) => assert!(l == len && !len_ok),
        Err(PrdtError::Misaligned(a)) => assert!(len_ok && a == addr && addr % 4 != 0),
        Err(PrdtError::Above4G(_)) => {
            assert!(len_ok && !s64 && addr.saturating_add(u64::from(len)) > 1 << 32)
        }
        Err(PrdtError::Overflow(_)) => {
            assert!(len_ok && s64 && addr > u64::MAX - (u64::from(len) - 1))
        }
    }
}

/// The CQE codec round-trips; the UCD base and SQ id partition the first
/// quadword.
#[kani::proof]
fn cqe_roundtrip() {
    let iid: u8 = kani::any();
    let ext: u8 = kani::any();
    kani::assume(iid < 16 && ext < 16);
    let c = CqEntry {
        command_desc_base_addr: kani::any(),
        response_upiu_length: kani::any(),
        response_upiu_offset: kani::any(),
        prd_table_length: kani::any(),
        prd_table_offset: kani::any(),
        overall_status: kani::any(),
        extended_error_code: kani::any(),
        task_tag: kani::any(),
        lun: kani::any(),
        iid,
        ext_iid: ext,
    };
    assert_eq!(CqEntry::read(&c.encode()[..], 0), c);
    assert_eq!(c.ucd_base() & 0x7f, 0);
    assert!(c.sq_id() < 32);
    assert!(c.ocs() < 16);
}

/// UCD sizes: 128-byte multiples covering both UPIU areas and the PRDT,
/// with less than 128 bytes of padding.
#[kani::proof]
fn ucd_size_bounds() {
    let n: u16 = kani::any();
    let s = ucd_size(n);
    let raw = 1024 + usize::from(n) * 16;
    assert!(s % 128 == 0 && s >= raw && s < raw + 128);
}

/// `index_of` (the UFSHCI 4.0 CQE tag derivation) names a UCD only at an
/// exact UCD boundary inside the pool.
#[kani::proof]
fn ucd_index_of_is_exact() {
    let base: u64 = kani::any();
    let addr: u64 = kani::any();
    let n: u16 = kani::any();
    let slots: u32 = kani::any();
    kani::assume(n <= 512 && slots <= 256);
    kani::assume(base < 1 << 48 && addr < 1 << 48);
    let size = ucd_size(n);
    if let Some(i) = index_of(addr, base, size, slots) {
        assert!(i < slots);
        assert_eq!(base + u64::from(i) * size as u64, addr);
    }
}

/// And it inverts `base + i * size` for every UCD of the pool, so that an
/// address it names none for is at none of them.
#[kani::proof]
fn ucd_index_of_inverts() {
    let base: u64 = kani::any();
    let n: u16 = kani::any();
    let slots: u32 = kani::any();
    kani::assume(n <= 512 && slots <= 256);
    kani::assume(base < 1 << 48);
    let size = ucd_size(n);
    let i: u32 = kani::any();
    kani::assume(i < slots);
    assert_eq!(
        index_of(base + u64::from(i) * size as u64, base, size, slots),
        Some(i)
    );
}

/// MCQ tag from a CQE on UFSHCI 4.1+: inside the queue's range or `None`.
#[kani::proof]
fn cqe_task_tag_in_range() {
    let tag: u8 = kani::any();
    let base: u8 = kani::any();
    let depth: u8 = kani::any();
    kani::assume(depth <= 64 && u16::from(base) + u16::from(depth) <= 256);
    let c = CqEntry {
        task_tag: tag,
        ..CqEntry::default()
    };
    match crate::mcq::cqe_index(&c, true, base, depth, 0, 1024) {
        Some(i) => {
            assert!(i < u32::from(depth));
            assert_eq!(u32::from(base) + i, u32::from(tag));
        }
        None => assert!(tag < base || u32::from(tag) >= u32::from(base) + u32::from(depth)),
    }
}

/// `ufshcd_transfer_rsp_status()`: aborted and untouched descriptors are
/// requeued, GOOD over a RESPONSE UPIU is good, and the quirk only ever
/// turns an OCS into success.
#[kani::proof]
fn outcome_follows_linux() {
    let h = any_header();
    let o: u8 = kani::any();
    let quirk: bool = kani::any();
    let q = if quirk {
        Quirks::BROKEN_OCS_FATAL_ERROR
    } else {
        Quirks::NONE
    };
    let r = outcome(o, &h, q);
    let masked = o & ocs::MASK;
    let forced = quirk && (h.response != 0 || h.status != 0);
    if !forced && (masked == ocs::ABORTED || masked == ocs::INVALID_COMMAND_STATUS) {
        assert!(matches!(r, Outcome::Requeue { .. }));
    }
    if (masked == ocs::SUCCESS || forced) && h.transaction_code == 0x21 && h.status == 0 {
        assert!(r.is_good());
    }
    if r.is_good() {
        assert!(masked == ocs::SUCCESS || forced);
    }
}

/// `ufshcd_update_uic_error()`: each flag exactly when Linux sets it; NAC
/// and replay only with the quirk, and never both.
#[kani::proof]
fn uic_error_flags() {
    let u = UicErrors {
        pa: kani::any(),
        dl: kani::any(),
        nl: kani::any(),
        tl: kani::any(),
        dme: kani::any(),
    };
    let nac: bool = kani::any();
    let pwr: bool = kani::any();
    let f = u.flags(nac, pwr);
    let v = |r: u32, m: u32| r & 0x8000_0000 != 0 && r & m != 0;
    assert_eq!(
        f & uic_err::PA_GENERIC != 0,
        v(u.pa, 0x1f) && u.pa & 0x10 != 0 && !pwr
    );
    assert_eq!(
        f & uic_err::DL_PA_INIT != 0,
        v(u.dl, 0xffff) && u.dl & 0x2000 != 0
    );
    assert_eq!(f & uic_err::NL != 0, v(u.nl, 0x7));
    assert_eq!(f & uic_err::TL != 0, v(u.tl, 0x7f));
    assert_eq!(
        f & uic_err::DME != 0,
        u.dme & 0x8000_0000 != 0 && u.dme & 1 != 0
    );
    let nr = f & (uic_err::DL_NAC_RECEIVED | uic_err::DL_TCX_REPLAY);
    assert!(nac || nr == 0);
    assert!(nr != (uic_err::DL_NAC_RECEIVED | uic_err::DL_TCX_REPLAY));
    assert!(f & uic_err::DL_PA_INIT == 0 || nr == 0);
}

/// Recording any fatal `IS` bit queues the handler and the plan is a
/// reset; nothing recorded means nothing to do; a plan is `Abort` only
/// without fatal state.
#[kani::proof]
fn error_plan() {
    let mut s = ErrorState {
        saved_err: kani::any(),
        saved_uic_err: kani::any(),
        force_reset: kani::any(),
        link_broken: kani::any(),
    };
    let is: u32 = kani::any();
    let u = UicErrors {
        pa: kani::any(),
        dl: kani::any(),
        nl: kani::any(),
        tl: kani::any(),
        dme: kani::any(),
    };
    let before = s;
    let queued = s.record(is, Some(&u), kani::any(), false);
    if is & regs::INT_FATAL_ERRORS != 0 {
        assert!(queued);
        assert_eq!(s.next_step(), Escalation::Reset);
    }
    if !queued {
        assert_eq!(s, before);
    }
    match s.next_step() {
        Escalation::Nothing => assert!(!s.pending()),
        Escalation::Abort { .. } => assert!(!s.needs_reset_now() && s.pending()),
        Escalation::Reset => assert!(s.pending()),
    }
}

/// `Tags` iteration yields exactly the members, ascending.
#[kani::proof]
#[kani::unwind(18)]
fn tag_set_iterates_members() {
    let base: u8 = kani::any();
    let mask: u16 = kani::any();
    kani::assume(u16::from(base) + 16 <= 256);
    let s = Tags {
        base,
        mask: u64::from(mask),
    };
    let mut n = 0;
    let mut last: Option<Tag> = None;
    for t in s {
        assert!(s.contains(t));
        assert!(last.is_none_or(|l| l < t));
        last = Some(t);
        n += 1;
    }
    assert_eq!(n, mask.count_ones());
}

/// An interrupt's classification: errors are exactly `UFSHCD_ERROR_MASK`
/// bits, the bits the IRQ side leaves for the control path are exactly
/// the UIC command and power-mode bits, and an all-ones read (a departed
/// controller) is recognised.
#[kani::proof]
fn irq_classification() {
    let is: u32 = kani::any();
    let irq = Irq {
        is: regs::Intr(is),
        uic: None,
    };
    assert_eq!(irq.errors(), is & regs::UFSHCD_ERROR_MASK != 0);
    assert_eq!(irq.uic_event(), is & CONTROL_PATH_BITS != 0);
    assert_eq!(
        CONTROL_PATH_BITS,
        regs::UIC_COMMAND_COMPL | regs::UIC_POWER_MODE | regs::UFSHCD_UIC_HIBERN8_MASK
    );
    assert!(CONTROL_PATH_BITS & regs::UFSHCD_ERROR_MASK == 0);
    assert_eq!(irq.is_gone(), is == u32::MAX);
    assert_eq!(irq.is_empty(), is == 0);
}

/// Query requests round-trip their fields, the data segment length is set
/// only for WRITE DESCRIPTOR, and task management requests carry the LUN
/// twice.
#[kani::proof]
fn query_and_task_roundtrip() {
    let q = Query {
        opcode: kani::any(),
        idn: kani::any(),
        index: kani::any(),
        selector: kani::any(),
        length: kani::any(),
        value: kani::any(),
    };
    let tag: u8 = kani::any();
    let f: u8 = kani::any();
    let b = query_request(tag, f, &q);
    assert_eq!(Query::read(&b[..], 0), q);
    let h = Header::decode(&[
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11],
    ]);
    assert_eq!(h.task_tag, tag);
    assert_eq!(h.data_segment_length != 0, q.opcode == 2 && q.length != 0);
    let t = TaskRequest {
        lun: kani::any(),
        task_tag: kani::any(),
        function: kani::any(),
        target_tag: kani::any(),
        param3: kani::any(),
    };
    let tb = t.encode();
    assert_eq!(TaskRequest::read(&tb[..], 0), t);
    assert_eq!(tb[2], t.lun);
    assert_eq!(
        u32::from_be_bytes([tb[12], tb[13], tb[14], tb[15]]),
        u32::from(t.lun)
    );
}

/// UIC argument and power-mode packing.
#[kani::proof]
fn uic_packing() {
    let a: u16 = kani::any();
    let s: u16 = kani::any();
    let v = mib_sel(a, s);
    assert_eq!(attr_id(v), a);
    assert_eq!(v as u16, s);
    let rx: u8 = kani::any();
    let tx: u8 = kani::any();
    kani::assume(rx < 16 && tx < 16);
    assert_eq!(pwr_mode::decode(pwr_mode::encode(rx, tx)), (rx, tx));
    let p = PaLayerAttr {
        gear_rx: kani::any(),
        gear_tx: kani::any(),
        lane_rx: kani::any(),
        lane_tx: kani::any(),
        pwr_rx: rx,
        pwr_tx: tx,
        hs_rate: kani::any(),
    };
    let skip: bool = kani::any();
    let (_, n) = p.dme_sets(skip);
    assert!(n >= 6 && n <= 16);
}

/// Capability decoding stays in the spec's ranges; the version
/// normalisation is the identity for 2.x+ and Linux's expression for 1.x.
#[kani::proof]
fn cap_and_version() {
    let c = Cap(kani::any());
    assert!((1..=32).contains(&c.nutrs_sdb()));
    assert!((1..=256).contains(&c.mac()));
    assert!((1..=8).contains(&c.nutmrs()));
    let raw: u32 = kani::any();
    let v = regs::normalize_version(raw);
    if raw & 0x1_0000 == 0 {
        assert_eq!(v, raw);
    } else {
        assert!(v == 0x100 || v == 0x1100);
    }
}

/// Descriptor parsers never panic and never read past the buffer, for
/// every 96-byte input; a parsed descriptor's header matched.
#[kani::proof]
fn descriptor_parsers_total() {
    let b: [u8; 96] = kani::any();
    if let Ok(d) = DeviceDesc::parse(&b[..]) {
        assert_eq!(b[1], 0);
        assert!(usize::from(d.length) >= DeviceDesc::MIN_LEN);
    }
    if GeometryDesc::parse(&b[..]).is_ok() {
        assert_eq!(b[1], 7);
    }
    if let Ok(u) = UnitDesc::parse(&b[..]) {
        assert_eq!(b[1], 2);
        assert_eq!(u.block_bytes().is_some(), u.logical_block_size < 32);
    }
}

/// Idle timer fields never overlap. The host accepts only nonzero intervals.
#[kani::proof]
fn idle_timer_fields() {
    let count: u16 = kani::any();
    let scale: u8 = kani::any();
    let encoded = crate::platform::IdleTimer::new(count, scale);
    assert_eq!(encoded.is_some(), count > 0 && count <= 1023 && scale <= 7);
    if let Some(t) = encoded {
        assert_eq!(t.raw() & 0x3ff, u32::from(count));
        assert_eq!(t.raw() >> 10, u32::from(scale));
    }
}

/// Peer PA_TActivate is left untouched if already greater. Otherwise
/// choose the smallest representable value satisfying the constraint.
#[kani::proof]
fn peer_activation_minimal() {
    let a = u32::from(kani::any::<u8>());
    let b = u32::from(kani::any::<u8>());
    let ha: u32 = kani::any();
    let hb: u32 = kani::any();
    kani::assume(ha >= 1 && ha <= 6 && hb >= 1 && hb <= 6);
    let units = [0, 1, 4, 8, 16, 32, 100];
    let host = a * units[ha as usize];
    let unit = units[hb as usize];
    match crate::platform::activation(a, ha, b, hb) {
        Ok(None) => assert!(host < b * unit),
        Ok(Some(n)) => {
            assert!(n > b && n <= 255);
            assert!(host < n * unit && host >= (n - 1) * unit);
        }
        Err(_) => assert!(host >= 255 * unit),
    }
}

/// A successful mode is symmetric and bounded by both endpoints.
#[kani::proof]
fn phy_mode_limits() {
    use crate::platform::{Limits, Series};
    let l = Limits {
        lanes: kani::any(),
        hs_gear: kani::any(),
        series: if kani::any() { Series::A } else { Series::B },
    };
    let p = PaLayerAttr {
        lane_rx: kani::any(),
        lane_tx: kani::any(),
        gear_rx: kani::any(),
        gear_tx: kani::any(),
        pwr_rx: kani::any(),
        pwr_tx: kani::any(),
        hs_rate: kani::any(),
    };
    if let Ok(q) = l.negotiate(p) {
        assert_eq!(q.lane_rx, q.lane_tx);
        assert!(q.lane_rx > 0 && q.lane_rx <= p.lane_rx && q.lane_tx <= p.lane_tx);
        assert!(q.lane_rx <= u32::from(l.lanes) && q.lane_rx <= 2);
        assert_eq!(q.gear_rx, q.gear_tx);
        assert!(q.gear_rx > 0 && q.gear_rx <= p.gear_rx && q.gear_tx <= p.gear_tx);
        assert!(q.gear_rx <= 5);
        if q.any_fast() {
            assert_eq!(q.hs_rate, l.series as u32);
            assert!(q.gear_rx <= u32::from(l.hs_gear));
        } else {
            assert_eq!(q.hs_rate, 0);
        }
    }
}

/// The v4 counter moved, but the divider and gating bits did not.
#[kani::proof]
fn qunipro_clock_fields() {
    use crate::qcom::{Rates, Revision, Timers};
    let raw: u32 = kani::any();
    let old: u32 = kani::any();
    let rates = Rates {
        core: kani::any(),
        unipro: kani::any(),
    };
    let Ok(rev) = Revision::decode(raw) else {
        assert!(raw < 0x2000_0000);
        return;
    };
    assert_eq!(u32::from(rev.major), raw >> 28);
    assert_eq!(u32::from(rev.minor), raw >> 16 & 4095);
    assert_eq!(rev.step, raw as u16);
    if let Ok(t) = Timers::for_rates(rev, rates) {
        let updated = t.core_clock(old);
        let counter = if rev.major >= 4 {
            updated >> 16 & 4095
        } else {
            updated & 255
        };
        assert_eq!(counter, rates.unipro.div_ceil(1_000_000));
        assert_eq!(updated & 256, 0);
        assert_eq!(updated & !(t.mask | 512), old & !(t.mask | 512));
        assert_eq!(updated & 512 != 0, t.dme_gating || old & 512 != 0);
        assert_eq!(t.cycles_40ns.is_some(), rev.major >= 4);
        assert!(t.sys1clk >= 1);
    }
}

/// An accepted clock is one whose cycles per microsecond fit their field,
/// and those are its whole MHz.
#[kani::proof]
fn exynos_mclk() {
    let hz: u32 = kani::any();
    let unit: u32 = kani::any();
    kani::assume(unit == 1_000_000);
    if let Ok(t) = crate::exynos::phy::Timings::for_mclk(hz) {
        assert!(hz >= 1_000_000 && hz < 1_024_000_000);
        assert!(t.cycles_us > 0 && t.cycles_us < 1024);
        let whole = t.cycles_us * unit;
        assert!(whole <= hz && hz - whole < unit);
    }
}

/// The line resets last 3.2 ms and 1 ms in whole clock cycles. The divisors
/// are variables with one value: that makes the solver multiply the way it
/// divides.
#[kani::proof]
fn exynos_line_resets() {
    let hz: u32 = kani::any();
    let (tx, rx): (u32, u32) = (kani::any(), kani::any());
    kani::assume(tx == 625 && rx == 1000);
    if let Ok(t) = crate::exynos::phy::Timings::for_mclk(hz) {
        let decode = |x: [u8; 3]| u32::from_be_bytes([0, x[0], x[1], x[2]]);
        let whole = decode(t.tx_reset) * tx;
        assert!(whole <= 2 * hz && 2 * hz - whole < tx);
        let whole = decode(t.rx_reset) * rx;
        assert!(whole <= hz && hz - whole < rx);
    }
}

/// Preserve the adaptation unit and choose the first valid length.
/// One task may change only its own nexus bit.
#[kani::proof]
fn exynos_adaptation_and_nexus() {
    let n: u8 = kani::any();
    let corrected = crate::exynos::phy::adapt_length(n);
    assert_eq!(n >> 7, corrected >> 7);
    assert!(corrected >= n);
    if n < 128 {
        assert!((corrected + 1) % 4 == 0 && corrected - n <= 3);
    } else {
        assert_eq!(corrected, n.max(0x82));
    }
    let index: u8 = kani::any();
    let old: u32 = kani::any();
    let op: u8 = kani::any();
    let new = crate::exynos::task_nexus(old, index, op);
    if index >= 8 {
        assert_eq!(old, new);
    } else {
        let bit = 1u32 << index;
        assert_eq!(old & !bit, new & !bit);
        match op {
            1 | 128 => assert_ne!(new & bit, 0),
            2 | 4 | 8 | 129 => assert_eq!(new & bit, 0),
            _ => assert_eq!(old, new),
        }
    }
}

/// PRDT stride and extended keyslot metadata. Reserved and IV bytes
/// cannot leak between requests when reusing a command descriptor.
#[kani::proof]
fn exynos_fmp_entry() {
    use crate::exynos::fmp::{Context, entry};
    let n: u16 = kani::any();
    let stride = crate::ucd::size_for(n, Quirks::FMP_PRDT);
    assert_eq!(stride, 1024 + usize::from(n) * 128);
    let active: bool = kani::any();
    let slot: u8 = kani::any();
    let dun: u64 = kani::any();
    let i: u16 = kani::any();
    let addr: u32 = kani::any();
    let seg = hw::Segment::new(BusAddr(u64::from(addr & !3)), 4096);
    let r = entry(seg, true, active.then_some(Context { slot, dun }), i);
    assert_eq!(
        r.is_ok(),
        !active || (slot < 15 && dun <= u64::MAX - u64::from(i))
    );
    if let Ok(e) = r {
        assert_eq!(read_prdt_entry(&e[..], 0), (seg.addr, 4096));
        assert_eq!(e[15] >> 7, u8::from(active));
        assert_eq!(e[14] >> 2, if active { slot } else { 0 });
        let iv = u64::from_be_bytes([e[24], e[25], e[26], e[27], e[28], e[29], e[30], e[31]]);
        assert_eq!(iv, if active { dun + u64::from(i) } else { 0 });
        let byte: u8 = kani::any();
        kani::assume(byte < 128 && (byte >= 32 || (byte >= 16 && byte < 24)));
        assert_eq!(e[usize::from(byte)], 0);
    }
}

#[kani::proof]
fn query_qword_occupies_osf3() {
    let tag: u8 = kani::any();
    let value: u64 = kani::any();
    let query = Query {
        opcode: 4,
        idn: 0x30,
        ..Query::default()
    };
    let b = crate::wire::upiu::query_qword(tag, &query, value);
    assert_eq!(crate::wire::upiu::qword_value(&b), value);
    assert_eq!(b[3], tag);
    assert_eq!(b[10..16], [0, 0, 4, 0x30, 0, 0]);
    assert_eq!(b[16..24], value.to_be_bytes());
    assert_eq!(b[24..32], [0; 8]);
}

#[kani::proof]
fn kdn_monitor_mode() {
    let raw = kani::any();
    assert_eq!(
        crate::exynos::fmp::configured(raw),
        raw & 1 != 0 && raw & 2 == 0
    );
}

#[kani::proof]
fn qunipro_speed_key() {
    use crate::platform::Series;
    use crate::qcom::Speed;
    use crate::wire::uic::{PaLayerAttr, is_fast};
    let p = PaLayerAttr {
        gear_rx: kani::any(),
        gear_tx: kani::any(),
        lane_rx: kani::any(),
        lane_tx: kani::any(),
        pwr_rx: kani::any(),
        pwr_tx: kani::any(),
        hs_rate: kani::any(),
    };
    let key = Speed::from_mode(p);
    assert_eq!(matches!(key, Speed::Min), p.pwr_rx == 0 && p.pwr_tx == 0);
    assert_eq!(
        matches!(key, Speed::Hs { .. }),
        is_fast(p.pwr_rx) || is_fast(p.pwr_tx)
    );
    match key {
        Speed::Min => {}
        Speed::Max => unreachable!(),
        Speed::Pwm { gear, lanes } | Speed::Hs { gear, lanes, .. } => {
            assert!(gear >= p.gear_rx && gear >= p.gear_tx && gear != 0);
            assert!(lanes >= p.lane_rx && lanes >= p.lane_tx && lanes != 0);
            if let Speed::Hs { series, .. } = key {
                assert_eq!(series == Series::B, p.hs_rate == 2);
            }
        }
    }
}

#[kani::proof]
fn iocc_encoding() {
    let offset: usize = kani::any();
    let mask: u32 = kani::any();
    let value: u32 = kani::any();
    let f = crate::exynos::Iocc::new(hw::Reg::new(offset), mask, value);
    assert_eq!(
        f.is_some(),
        offset & 3 == 0 && offset != 0x400 && value > 0 && value & mask == value
    );
}
