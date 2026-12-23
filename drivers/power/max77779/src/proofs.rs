use crate::{Pin, charger, wire};
#[kani::proof]
fn scratch() {
    let offset: u16 = kani::any();
    if let Some((page, reg, lane)) = wire::location(offset) {
        assert!(page < 4 && reg >= 128 && lane < 2);
        assert_eq!(
            offset,
            (u16::from(page) << 8) + u16::from(reg - 128) * 2 + u16::from(lane)
        );
    } else {
        assert!(offset >= 1024);
    }
}
#[kani::proof]
fn limits() {
    let rate: u32 = kani::any();
    if let Some(code) = charger::current(rate) {
        assert!((3..=60).contains(&code));
        if code == 60 {
            assert_eq!(rate, 4_000_000);
        } else {
            assert!(200_000 + u32::from(code - 3) * 66_670 <= rate);
        }
    }
    if let Some(code) = charger::input(rate) {
        assert!(code <= 127);
        assert!(if code == 1 {
            rate >= 100_000
        } else {
            125_000 + u32::from(code - 4) * 25_000 <= rate
        });
    }
}
#[kani::proof]
fn units() {
    let word: u16 = kani::any();
    assert!(wire::voltage_uv(word) < 5_120_000);
    assert_eq!(
        wire::temperature(word),
        (i32::from(word.cast_signed()) * 10 / 256) as i16
    );
    if let Some(pin) = Pin::new(kani::any()) {
        assert!(pin.bit().is_power_of_two());
    }
}

/// `usize::is_multiple_of`: is nothing left when `n` is split into a multiple
/// of `d` and less than `d`. Solvers are slow at finding that split and quick
/// at checking one.
fn is_multiple_of(n: usize, d: usize) -> bool {
    let (multiple, left): (usize, usize) = (kani::any(), kani::any());
    kani::assume(left < d && multiple.checked_mul(d) == n.checked_sub(left) && left <= n);
    left == 0
}

/// Every size is accepted exactly when it is the header, the three extra
/// packets and one or more whole packets of data. Sizes are put together from
/// packets and bytes, which gives each of them.
#[kani::proof]
#[kani::stub(usize::is_multiple_of, is_multiple_of)]
fn framed() {
    use crate::firmware::{PACKET, data_len};
    let (packets, bytes): (usize, usize) = (kani::any(), kani::any());
    kani::assume(bytes < PACKET);
    let extra = 8 + 3 * PACKET;
    let Some(size) = packets
        .checked_mul(PACKET)
        .and_then(|n| n.checked_add(extra + bytes))
    else {
        return;
    };
    let whole = bytes == 0 && packets > 0;
    assert_eq!(data_len(size), whole.then_some(size - extra));
}

/// Whole packets stay whole in frames: what is left behind the full frames
/// is packets too, and less than a frame.
#[kani::proof]
fn framed_last() {
    use crate::firmware::{FRAME, PACKET};
    let (frames, packets): (usize, usize) = (kani::any(), kani::any());
    kani::assume(packets < FRAME / PACKET);
    let last = packets * PACKET;
    assert!(last <= FRAME - PACKET);
    let Some(len) = frames.checked_mul(FRAME).and_then(|n| n.checked_add(last)) else {
        return;
    };
    assert_eq!((frames * (FRAME / PACKET) + packets) * PACKET, len);
}

/// Smaller sizes have no data.
#[kani::proof]
fn framed_needs_data() {
    use crate::firmware::{PACKET, data_len};
    let size: usize = kani::any();
    kani::assume(size <= 8 + 3 * PACKET);
    assert_eq!(data_len(size), None);
}

#[kani::proof]
fn charge_trip() {
    let ua: u32 = kani::any();
    if let Ok(v) = crate::protection::cop(ua) {
        let set = u32::from(v) * 500;
        assert!(set > 0 && set <= ua && ua - set < 500);
    }
    let ma: u16 = kani::any();
    let secs: u16 = kani::any();
    if let Some(v) = crate::protection::topoff(ma, secs) {
        assert!(v < 64);
        assert!(u16::from(v >> 3) * 600 <= secs);
        assert!(u16::from(v & 7) * 50 + 150 <= ma);
    }
}

#[kani::proof]
fn source_fields() {
    let ma: u16 = kani::any();
    let mv: u16 = kani::any();
    if let Some(code) = crate::paths::otg_limit(ma) {
        assert!(code <= 11);
        assert!(if code == 0 {
            ma == 0
        } else {
            500 + (u16::from(code) - 1) * 100 <= ma
        });
    }
    if let Some(code) = crate::paths::bypass(mv) {
        assert!(code <= 140 && 5000 + u16::from(code) * 50 <= mv);
    }
}

#[kani::proof]
fn trip_fields() {
    use crate::droop::{current, priority, voltage};
    let v: u16 = kani::any();
    let b: u16 = kani::any();
    if let Some(c) = current(b, v) {
        assert!(c <= 31 && b > 0);
        assert_eq!(b + 200 * u16::from(c), v);
    }
    if let Some(c) = voltage(v) {
        assert!(c <= 15);
        assert_eq!(2600 + 50 * u16::from(c), v);
    }
    let bits: u8 = kani::any();
    if let Some(p) = priority(bits) {
        assert_ne!(bits & p.bit(), 0);
        assert_eq!(p.group() & p.bit(), p.bit());
        assert_eq!(p.counter() << 4, p.bit());
    } else {
        assert_eq!(bits & 0xf0, 0);
    }
}
#[kani::proof]
fn empty_hysteresis() {
    let base: u16 = kani::any();
    let offset: i16 = kani::any();
    let hold: u16 = kani::any();
    if let Some(next) = crate::health::cutoff(base, offset, hold) {
        let target = i32::from(base >> 7) * 10 + i32::from(offset);
        assert!(target > 0);
        assert_eq!(i32::from(next >> 7), target / 10);
        assert!((next & 127) >= (base & 127));
        assert!(i32::from(next & 127) * 40 > target + i32::from((hold >> 5) & 127) * 10);
    }
}
#[kani::proof]
fn learned_state() {
    let d = crate::gauge::Learned {
        residual: [0; 4],
        full_nom: kani::any(),
        full_rep: kani::any(),
        cycles: kani::any(),
        rcomp0: kani::any(),
        tempco: kani::any(),
    };
    let design: u16 = kani::any();
    if crate::record::valid(d, design) {
        assert!(design != 0 && d.rcomp0 > 0 && d.tempco > 0);
        assert!(d.cycles < u16::MAX);
        assert!(d.full_rep >= design / 2);
        assert!(u32::from(d.full_nom) * 100 <= u32::from(design) * 110);
    }
}
#[kani::proof]
fn soft_limit() {
    let cfg = crate::protection::WirelessLimit::linux(kani::any());
    let old: u32 = kani::any();
    let limited: bool = kani::any();
    let measured: u32 = kani::any();
    let v = cfg.vote(old, measured, limited);
    assert!(v <= cfg.ceiling_ua);
    if old > 0 && !limited {
        assert!(v <= old);
    }
    if old > 0 && limited {
        assert!(v <= old.saturating_add(cfg.step_ua));
    }
}
#[kani::proof]
fn charge_notifications_use_only_the_internal_owner() {
    use crate::{
        irq::{Causes, Pending},
        termination::Completion,
    };
    let pending = Pending::decode(
        Causes(kani::any()),
        Causes(kani::any()),
        Causes(kani::any()),
        Causes::INTERNAL,
    );
    let mut done = Completion::linux(4000).unwrap();
    let uv: Option<u32> = kani::any();
    let changes = done.on_irq(pending, uv);
    let bits = pending.internal.0;
    assert_eq!(changes.wired, bits & 0x40 != 0);
    assert_eq!(changes.wireless, bits & 0x20 != 0);
    assert_eq!(changes.charger, bits & 0x168 != 0);
    assert_eq!(
        done.latched(),
        bits & 0x160 == 0x100 && uv.is_some_and(|v| v >= 4_000_000)
    );
}

#[kani::proof]
fn firmware_counts() {
    let counters = crate::journal::Counts::decode(kani::any());
    let ok: bool = kani::any();
    let next = crate::journal::Counts::decode(counters.increment(ok));
    assert!(next.success >= counters.success && next.failed >= counters.failed);
    assert!(next.success <= 127 && next.failed <= 127);
    if ok {
        assert_eq!(next.failed, counters.failed);
    } else {
        assert_eq!(next.success, counters.success);
    }
}

#[kani::proof]
fn irq_addresses() {
    use crate::{Source, irq::Causes};
    let bit: u32 = kani::any();
    match Source::from_index(bit) {
        Some(src) => {
            assert!(bit < 8);
            assert_eq!(src.bit(), 1u8 << bit);
        }
        None => assert!(bit >= 8),
    }
    match Causes::line(bit) {
        Some(mask) => {
            assert!(bit < 16);
            assert_eq!(mask.0, 1u16 << bit);
        }
        None => assert!(bit >= 16),
    }
}
#[kani::proof]
fn charger_interrupt_ownership() {
    use crate::irq::{Causes, Pending};
    let status = Causes(kani::any());
    let enabled = Causes(kani::any());
    let nested = Causes(kani::any());
    let local = Causes(kani::any());
    let p = Pending::decode(status, enabled, nested, local);
    assert_eq!(
        p.masked.with(p.internal).with(p.nested).with(p.unclaimed),
        status
    );
    let active = p.nested.with(p.internal).with(p.unclaimed);
    assert_eq!(active.0, status.0 & enabled.0);
    assert!(!p.masked.intersects(enabled));
    assert!(!p.unclaimed.intersects(local.with(nested)));
    assert!(nested.contains(p.nested));
    assert!(local.contains(p.internal));
    assert!(!p.internal.intersects(nested));
    let updated = enabled.replace(nested, local);
    assert_eq!(updated.without(nested), enabled.without(nested));
    assert_eq!(updated.0 & nested.0, local.0 & nested.0);
}

#[kani::proof]
fn window() {
    let first: usize = kani::any();
    let remaining: usize = kani::any();
    let Some((page, offset, words)) = crate::vimon::window(first, remaining) else {
        assert!(first >= 496 || remaining == 0);
        return;
    };
    assert!(page <= 3 && offset >= 128);
    assert_eq!(first, usize::from(page) * 128 + usize::from(offset - 128));
    assert!(words != 0 && words <= remaining);
    assert!(first + words <= 496 && usize::from(offset) + words <= 256);
    assert!(remaining == words || first + words == 496 || usize::from(offset) + words == 256);
}

#[kani::proof]
fn cycle_units() {
    let raw = kani::any::<u16>();
    let rounded = crate::gauge::cycle_count(raw);
    assert_eq!(u32::from(rounded), (u32::from(raw) * 25 + 50) / 100);
    if raw < u16::MAX {
        let next = crate::gauge::cycle_count(raw + 1);
        assert!(next >= rounded && next - rounded <= 1);
    }
}
