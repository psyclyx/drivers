//! Kani bounded proofs for the pure parts of the PCI core.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-pci`. Each harness states a property over
//! every input of the given widths (bounded where noted) that a proptest
//! only samples.

#![allow(dead_code)]

use crate::assign::{Allocator, HostWindows, select_host_window};
use crate::bus::Bdf;
use crate::regs::{IO_SPACE_LIMIT, PCI_IO_RANGE_TYPE_32, PCI_PREF_RANGE_TYPE_64};
use crate::topology::WindowKind;
use crate::wire::aspm::{
    LinkState, decode_l12_threshold, disable_mask, effective_state, enable_mask,
    encode_l12_threshold, lnkctl_bits,
};
use crate::wire::bar::{
    BarKind, SizingReads, decode_rom_sizing, decode_sizing, encode_bar_high, encode_bar_low,
    encode_rom, sizing_readback,
};
use crate::wire::bridge::{
    BusNumbers, IoGranularity, IoWindowRegs, PrefWindowRegs, decode_io, decode_mem, decode_pref,
    encode_io, encode_mem, encode_pref,
};
use crate::wire::dpc::TriggerReason;
use crate::wire::hotplug::{MAX_ACTIONS, Slot, SlotCaps, SlotState, isr};
use crate::wire::msi::{multi_mask, multiple_for};
use crate::wire::pcie::{LinkSpeed, mps_bytes, mps_code, supported_speeds};
use crate::wire::sriov::{system_page_size, vf_bus, vf_devfn};
use crate::wire::{Range, align_up};

/// `Bdf` packing: the routing id and the ECAM offset are injective and
/// invert, for every bus/device/function.
#[kani::proof]
fn bdf_rid_and_ecam_roundtrip() {
    let bus: u8 = kani::any();
    let dev: u8 = kani::any();
    let func: u8 = kani::any();
    kani::assume(dev < 32 && func < 8);
    let b = Bdf::new(bus, dev, func);
    assert_eq!((b.bus, b.dev, b.func), (bus, dev, func));
    assert_eq!(Bdf::from_rid(b.rid()), b);
    assert_eq!(Bdf::from_devfn(bus, b.devfn()), b);
    let o = b.ecam_offset();
    assert!(o < 256 << 20 && o % 4096 == 0);
    assert_eq!(o >> 12, usize::from(b.rid()));
}

/// `align_up` returns the least multiple of a power-of-two `align` at or
/// above `x`, or saturates at the last aligned address.
#[kani::proof]
fn align_up_is_least_aligned_or_saturated() {
    let x: u64 = kani::any();
    let s: u32 = kani::any();
    kani::assume(s < 64);
    let a = 1u64 << s;
    let y = align_up(x, a);
    assert_eq!(y % a, 0);
    if x <= u64::MAX - (a - 1) {
        assert!(y >= x && y - x < a);
    } else {
        assert_eq!(y, u64::MAX & !(a - 1));
    }
}

/// `Range` arithmetic: `from_size` covers exactly `size` bytes when it does
/// not wrap, and `overlaps`/`contains` are consistent.
#[kani::proof]
fn range_size_and_relations() {
    let start: u64 = kani::any();
    let size: u64 = kani::any();
    kani::assume(size > 0 && start <= u64::MAX - (size - 1));
    let r = Range::from_size(start, size);
    assert_eq!(r.size(), size);
    assert!(!r.is_empty());
    assert!(r.contains(&r) && r.overlaps(&r));
    let o: Range = Range::new(kani::any(), kani::any());
    assert_eq!(r.overlaps(&o), o.overlaps(&r));
    if r.contains(&o) {
        assert!(r.overlaps(&o));
    }
}

/// Three first-fit allocations from one window are inside it, aligned,
/// and pairwise disjoint, whatever the sizes, alignments and window.
#[kani::proof]
#[kani::unwind(10)]
fn allocator_is_sound() {
    let start: u64 = kani::any();
    let len: u64 = kani::any();
    kani::assume(len > 0 && len <= 1 << 20 && start <= u64::MAX - len);
    let w = Range::from_size(start, len);
    let mut a = Allocator::new(w);
    let mut got: [Option<Range>; 3] = [None; 3];
    for g in &mut got {
        let size: u64 = kani::any();
        let shift: u32 = kani::any();
        kani::assume(size > 0 && size <= 1 << 20 && shift <= 20);
        *g = a.alloc(size, 1 << shift);
        if let Some(r) = *g {
            assert!(w.contains(&r));
            assert_eq!(r.start % (1 << shift), 0);
            assert_eq!(r.size(), size);
        }
    }
    for i in 0..3 {
        for j in i + 1..3 {
            if let (Some(x), Some(y)) = (got[i], got[j]) {
                assert!(!x.overlaps(&y));
            }
        }
    }
}

/// A 32-bit-limited allocation never ends above 4 GiB.
#[kani::proof]
#[kani::unwind(10)]
fn allocator_respects_the_limit() {
    let start: u64 = kani::any();
    let end: u64 = kani::any();
    kani::assume(start <= end);
    let mut a = Allocator::new(Range::new(start, end));
    let size: u64 = kani::any();
    let shift: u32 = kani::any();
    kani::assume(size > 0 && shift < 40);
    if let Some(r) = a.alloc_below(size, 1 << shift, crate::assign::MAX_MEM_32) {
        assert!(r.end <= crate::assign::MAX_MEM_32);
    }
}

/// The root-bus window choice never puts I/O in memory or memory in I/O,
/// and a 32-bit prefetchable BAR never lands in a 64-bit-only aperture.
#[kani::proof]
fn host_window_choice_matches_the_type() {
    let host = HostWindows {
        io: kani::any::<bool>().then(|| Range::new(0x1000, 0xffff)),
        mem: kani::any::<bool>().then(|| Range::new(0xc000_0000, 0xfebf_ffff)),
        pref: kani::any::<bool>().then(|| Range::new(0x80_0000_0000, 0xff_ffff_ffff)),
        pref_is_64: kani::any(),
    };
    let p: bool = kani::any();
    let kind = match kani::any::<u8>() % 3 {
        0 => BarKind::Io,
        1 => BarKind::Mem32 { prefetch: p },
        _ => BarKind::Mem64 { prefetch: p },
    };
    match select_host_window(&host, kind) {
        Some(WindowKind::Io) => assert!(kind == BarKind::Io && host.io.is_some()),
        Some(WindowKind::Mem) => assert!(kind.is_mem() && host.mem.is_some()),
        Some(WindowKind::Pref) => {
            assert!(kind.is_prefetch() && host.pref.is_some());
            assert!(kind.is_64() || !host.pref_is_64);
        }
        None => {}
    }
}

/// A BAR that answers the sizing write the way the spec requires decodes
/// to its kind, size and address: every kind, every power-of-two size the
/// kind can have, every aligned address.
#[kani::proof]
fn bar_sizing_roundtrip() {
    let sel: u8 = kani::any();
    let p: bool = kani::any();
    let kind = match sel % 3 {
        0 => BarKind::Io,
        1 => BarKind::Mem32 { prefetch: p },
        _ => BarKind::Mem64 { prefetch: p },
    };
    let shift: u32 = kani::any();
    match kind {
        BarKind::Io => kani::assume(shift >= 2 && shift <= 15),
        BarKind::Mem32 { .. } => kani::assume(shift >= 4 && shift <= 31),
        BarKind::Mem64 { .. } => kani::assume(shift >= 4 && shift <= 63),
    }
    let size = 1u64 << shift;
    let raw: u64 = kani::any();
    let mut addr = raw & !(size - 1);
    if !kind.is_64() {
        addr &= 0xffff_ffff;
    }
    if kind == BarKind::Io {
        addr &= 0xffff;
    }
    let lo = encode_bar_low(kind, addr);
    let lo_mask = sizing_readback(kind, size);
    let hi = kind
        .is_64()
        .then(|| (encode_bar_high(addr), (!(size - 1) >> 32) as u32));
    let d = decode_sizing(SizingReads { lo, lo_mask, hi }, IO_SPACE_LIMIT).unwrap();
    assert_eq!(d.kind, kind);
    assert_eq!(d.size, size);
    assert_eq!(d.base, addr);
}

/// An unimplemented BAR (reads zero after the sizing write) and a dead
/// function (all ones) size to nothing, whatever the register held.
#[kani::proof]
fn bar_sizing_rejects_absent() {
    let lo: u32 = kani::any();
    assert!(
        decode_sizing(
            SizingReads {
                lo,
                lo_mask: 0,
                hi: None
            },
            IO_SPACE_LIMIT
        )
        .is_none()
    );
    let r = SizingReads {
        lo: u32::MAX,
        lo_mask: u32::MAX,
        hi: None,
    };
    assert!(decode_sizing(r, IO_SPACE_LIMIT).is_none());
}

/// ROM sizing round trip: every ROM size from 2 KiB to 2 GiB.
#[kani::proof]
fn rom_sizing_roundtrip() {
    let shift: u32 = kani::any();
    kani::assume(shift >= 11 && shift <= 31);
    let size = 1u64 << shift;
    let addr = u64::from(kani::any::<u32>()) & !(size - 1);
    let en: bool = kani::any();
    let lo = encode_rom(addr, en);
    let mask = (!(size - 1) as u32 & 0xffff_f800) | u32::from(en);
    let d = decode_rom_sizing(lo, mask).unwrap();
    assert_eq!((d.size, d.base, d.enabled), (size, addr, en));
}

/// The bus-number dword round-trips bit for bit.
#[kani::proof]
fn bus_numbers_roundtrip() {
    let d: u32 = kani::any();
    assert_eq!(BusNumbers::decode(d).encode(), d);
}

/// Memory windows: every 1 MiB-granular window below 4 GiB round-trips.
#[kani::proof]
fn mem_window_roundtrip() {
    let s: u64 = kani::any();
    let e: u64 = kani::any();
    kani::assume(s <= e && e < 4096);
    let r = Range::new(s << 20, ((e + 1) << 20) - 1);
    let l = encode_mem(Some(r));
    assert_eq!(decode_mem(l as u16, (l >> 16) as u16), Some(r));
    let c = encode_mem(None);
    assert_eq!(decode_mem(c as u16, (c >> 16) as u16), None);
}

/// Prefetchable windows: every 1 MiB-granular 64-bit window round-trips.
#[kani::proof]
fn pref_window_roundtrip() {
    let s: u64 = kani::any();
    let e: u64 = kani::any();
    kani::assume(s <= e && e < (1 << 44) - 1);
    let r = Range::new(s << 20, ((e + 1) << 20) - 1);
    let (l, bu, lu) = encode_pref(Some(r), true);
    let regs = PrefWindowRegs {
        base_lo: (l as u16) | PCI_PREF_RANGE_TYPE_64,
        limit_lo: ((l >> 16) as u16) | PCI_PREF_RANGE_TYPE_64,
        base_hi: bu,
        limit_hi: lu,
    };
    assert_eq!(decode_pref(regs), Some((r, true)));
}

/// I/O windows with 4 KiB granularity: every window in the 32-bit I/O
/// space round-trips.
#[kani::proof]
fn io_window_roundtrip() {
    let s: u64 = kani::any();
    let e: u64 = kani::any();
    kani::assume(s <= e && e < 1 << 20);
    let r = Range::new(s << 12, ((e + 1) << 12) - 1);
    let (l, up) = encode_io(Some(r), IoGranularity::K4);
    let regs = IoWindowRegs {
        base_lo: (l as u8) | PCI_IO_RANGE_TYPE_32,
        limit_lo: ((l >> 8) as u8) | PCI_IO_RANGE_TYPE_32,
        base_hi: up as u16,
        limit_hi: (up >> 16) as u16,
    };
    assert_eq!(decode_io(regs, IoGranularity::K4), Some(r));
}

/// MSI: `Multiple Message Enable` for `nvec` vectors grants the least
/// power of two at least `nvec`, and its mask covers exactly those.
#[kani::proof]
fn msi_multiple_and_mask() {
    let n: u8 = kani::any();
    kani::assume(n >= 1 && n <= 32);
    let m = multiple_for(n);
    let granted = 1u32 << m;
    assert!(granted >= u32::from(n) && granted < 2 * u32::from(n));
    assert_eq!(multi_mask(m).count_ones(), granted);
    assert_eq!(multi_mask(m).trailing_ones(), granted);
}

/// MPS/MRRS encodings invert on 128..=4096 and nothing else encodes.
#[kani::proof]
fn mps_encoding() {
    let c: u8 = kani::any();
    kani::assume(c <= 5);
    assert_eq!(mps_code(mps_bytes(c)), Some(c));
    let b: u32 = kani::any();
    if let Some(c) = mps_code(b) {
        assert_eq!(mps_bytes(c), b);
    }
}

/// The supported-speeds vector never claims a speed above Max Link Speed.
#[kani::proof]
fn supported_speeds_within_max() {
    let lnkcap: u32 = kani::any();
    let lnkcap2: u32 = kani::any();
    let v = supported_speeds(lnkcap, lnkcap2);
    assert_eq!(v & 1, 0);
    if let Some(f) = LinkSpeed::fastest_in(u32::from(v)) {
        assert!(u32::from(f.code()) <= lnkcap & 0xf);
    }
}

/// SR-IOV routing ids: the arithmetic never overflows and the bus/devfn
/// pair is the 16-bit routing id split, for every offset, stride and VF.
#[kani::proof]
fn vf_routing_ids() {
    let bus: u8 = kani::any();
    let pf: u8 = kani::any();
    let off: u16 = kani::any();
    let stride: u16 = kani::any();
    let id: u16 = kani::any();
    let rid =
        (u32::from(bus) << 8) + u32::from(pf) + u32::from(off) + u32::from(stride) * u32::from(id);
    assert_eq!(vf_devfn(pf, off, stride, id), rid as u8);
    match vf_bus(bus, pf, off, stride, id) {
        Some(b) => assert_eq!(u32::from(b), rid >> 8),
        None => assert!(rid >> 8 > 0xff),
    }
}

/// The SR-IOV system page size is one supported size, at least the
/// system page, and the least such.
#[kani::proof]
fn sriov_page_size() {
    let sup: u32 = kani::any();
    let shift: u32 = kani::any();
    kani::assume(shift >= 12 && shift < 44);
    if let Some(p) = system_page_size(sup, shift) {
        assert_eq!(p.count_ones(), 1);
        assert_ne!(sup & p, 0);
        assert!(p.trailing_zeros() >= shift - 12);
        assert_eq!(sup & (p - 1) & !((1u32 << (shift - 12)) - 1), 0);
    }
}

/// The LTR L1.2 threshold encoding never undershoots the threshold below
/// the saturation point, and stays within one unit above it.
#[kani::proof]
fn l12_threshold_encoding() {
    let us: u32 = kani::any();
    kani::assume(us <= 1 << 20);
    let (scale, value) = encode_l12_threshold(us);
    assert!(scale <= 5 && u64::from(value) <= 0x3ff);
    let ns = u64::from(us) * 1000;
    let got = decode_l12_threshold(scale, value).unwrap();
    if ns <= 0x3ff << 25 {
        assert!(got >= ns);
        assert!(got - ns < 1 << (5 * u32::from(scale)));
    }
}

/// ASPM state filtering: nothing enabled that the link cannot do, no
/// substate without L1, and the masks imply/remove L1 as Linux's do.
#[kani::proof]
fn aspm_state_rules() {
    let req = LinkState(kani::any());
    let cap = LinkState(kani::any());
    let dis = LinkState(kani::any());
    let now = LinkState(kani::any());
    let s = effective_state(req, cap, dis, now, true);
    assert_eq!(s.0 & !cap.0, 0);
    assert_eq!(s.0 & dis.0 & cap.0, 0);
    if !s.contains(LinkState::L1) {
        assert!(!s.intersects(LinkState::L1SS));
    }
    let e = enable_mask(req);
    if req.intersects(LinkState::L1SS) {
        assert!(e.contains(LinkState::L1));
    }
    let d = disable_mask(req);
    if req.contains(LinkState::L1) {
        assert!(d.contains(LinkState::L1SS));
    }
    let (up, dw) = lnkctl_bits(s);
    assert_eq!(up & 2 != 0, s.contains(LinkState::L1));
    assert_eq!(dw & 2 != 0, s.contains(LinkState::L1));
}

/// DPC trigger reasons round-trip through the status encoding.
#[kani::proof]
fn dpc_reason_roundtrip() {
    let st: u16 = kani::any();
    let r = TriggerReason::decode(st);
    assert_eq!(TriggerReason::decode(r.encode()), r);
}

/// The hotplug ISR acknowledges exactly the event bits it saw, never
/// hands `CC` to the state machine, and reports a power fault once.
#[kani::proof]
fn hotplug_isr() {
    let status: u16 = kani::any();
    let mut pfd: bool = kani::any();
    let before = pfd;
    let o = isr(status, &mut pfd);
    assert_eq!(o.events & 0x0010, 0);
    assert_eq!(o.ack & !status, 0);
    assert_eq!(o.events & !o.ack, 0);
    if before {
        assert_eq!(o.events & 0x0002, 0);
    }
    assert_eq!(pfd, before || status & 0x0002 != 0);
}

/// No hotplug event, from any state, yields more actions than an
/// `Actions` list holds: nothing Linux does is silently dropped.
#[kani::proof]
fn hotplug_actions_fit() {
    let state = match kani::any::<u8>() % 6 {
        0 => SlotState::Off,
        1 => SlotState::BlinkingOn,
        2 => SlotState::BlinkingOff,
        3 => SlotState::PowerOn,
        4 => SlotState::PowerOff,
        _ => SlotState::On,
    };
    let mut s = Slot {
        state,
        caps: SlotCaps::decode(kani::any()),
        power_fault_detected: kani::any(),
    };
    let a = match kani::any::<u8>() % 6 {
        0 => s.button_press(),
        1 => s.button_timer_fired(),
        2 => s.disable_request(),
        3 => s.presence_or_link_change(kani::any(), kani::any(), kani::any()),
        4 => s.enable_done(kani::any()),
        _ => s.disable_done(),
    };
    assert!(a.len() < MAX_ACTIONS);
}

/// Linux's three back-offs in `Timeouts::LINUX`, run through
/// `hw::wait::Backoff`'s schedule the way `wait::Paced` runs it (look;
/// stop at the deadline; sleep the interval cut to the deadline; double):
/// under a clock that advances by each sleep plus any late wake-up, the
/// RRS and reset-readiness waits look at most 17 times (Linux's 16
/// configuration-read retries over 60 s: sleeps of 1, 2, .. 16 384 ms and
/// the last cut to the bound) and the pending-transaction wait at most 4
/// (`pci_wait_for_pending()`: 0, 100, 300, 700 ms); woken on time, each
/// makes exactly that many looks and its last lands on the bound.
#[kani::proof]
#[kani::unwind(18)]
fn linux_backoffs_look_as_often_as_linux() {
    use hw::wait::Pace;
    let t = crate::ctrl::Timeouts::LINUX;
    let (b, most) = match kani::any::<u8>() % 3 {
        0 => (t.rrs, 17),
        1 => (t.reset_ready, 17),
        _ => (t.pending, 4),
    };
    let limit = b.bound.limit.as_nanos() as u64;
    let on_time: bool = kani::any();
    let (mut now, mut interval, mut looks) = (0u64, b.bound().poll, 0u32);
    loop {
        looks += 1;
        if now >= limit {
            break;
        }
        let sleep = (interval.as_nanos() as u64).min(limit - now);
        let late = if on_time {
            0
        } else {
            u64::from(kani::any::<u32>())
        };
        now += sleep + late;
        interval = b.next(interval);
    }
    assert!(looks <= most);
    if on_time {
        assert_eq!((now, looks), (limit, most));
    }
}

/// The ECAM maps decode any function's header offset to the row Linux
/// names, and never to a row of another function.
#[kani::proof]
#[kani::unwind(33)]
fn ecam_map_lookup_stays_in_the_function() {
    let func: usize = kani::any();
    kani::assume(func < crate::regs::ECAM_FUNCTIONS);
    let off: usize = kani::any();
    kani::assume(off < 0x40);
    if let Some(hit) = hw::regmap::lookup(crate::regs::ECAM, (func << 12) | off) {
        assert_eq!(hit.index, func);
        assert_eq!(hit.reg.offset + hit.byte, off);
    }
}

/// `quirk_jmicron_ata()`'s register rewrite: for every JMB36x and any
/// firmware value, the bits outside the cleared masks are kept, the
/// result never sets a bit Linux does not, and conf5 changes only in bit
/// 24; other ids are not touched.
#[kani::proof]
fn jmicron_conf_keeps_firmware_bits() {
    let device: u16 = kani::any();
    let conf1: u32 = kani::any();
    let conf5: u32 = kani::any();
    match crate::quirks::jmicron_conf(device, conf1, conf5) {
        Some((c1, c5)) => {
            assert!((0x2360..=0x2369).contains(&device) && device != 0x2367);
            assert_eq!(
                c1 & !0x00CF_F302 & !0x00C2_A1B3,
                conf1 & !0x00CF_F302 & !0x00C2_A1B3
            );
            assert_eq!(c1 & 0x00CF_F302 & !0x00C2_A1B3, 0);
            assert_eq!(c5 & !(1 << 24), conf5 & !(1 << 24));
        }
        None => assert!(!matches!(device, 0x2360..=0x2366 | 0x2368 | 0x2369)),
    }
}

/// A DMA alias quirk always names another function of the same slot.
#[kani::proof]
fn dma_alias_is_another_function_of_the_slot() {
    use crate::quirks::Quirks;
    let bus: u8 = kani::any();
    let dev: u8 = kani::any();
    let func: u8 = kani::any();
    kani::assume(dev < 32 && func < 8);
    let fn0: bool = kani::any();
    let fn1: bool = kani::any();
    let mut q = Quirks::NONE;
    if fn0 {
        q = q.with(Quirks::DMA_ALIAS_FN0);
    }
    if fn1 {
        q = q.with(Quirks::DMA_ALIAS_FN1);
    }
    if let Some(a) = crate::quirks::dma_alias(Bdf::new(bus, dev, func), q) {
        assert_eq!((a.bus, a.dev), (bus, dev));
        assert_ne!(a.func, func);
        assert!(a.func <= 1);
    }
}
